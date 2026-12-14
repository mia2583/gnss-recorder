package io.github.mia2583.gnssrecorder;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * 녹화한 휴대폰 원시 측정값 · 궤도 메시지 · RTCM 만으로 정지 위치를 구한다.
 * epoch 마다 가중 최소제곱으로 위치를 풀고, 처음 WARMUP_S 를 버린 뒤 수평 기하 중앙값을 최종 위치로 한다.
 * 보정: RTCM 에 있는 위성은 기준국 보정값, 없는 위성은 모델(위성 시계 · TGD · Klobuchar · 대류권).
 */
final class PhonePositioner {
    static final double WARMUP_S = 60;
    private static final double C = Orbit.C_MPS;
    private static final double WEEK_S = Orbit.WEEK_S;
    private static final long WEEK_NS = 604_800_000_000_000L;
    private static final long DAY_NS = 86_400_000_000_000L;
    private static final double BDT_OFFSET_S = 14; // GPS 시각 - BDS 시각
    private static final double MOSCOW_OFFSET_S = 10800;
    private static final int DEFAULT_LEAP_S = 18;
    // 측정값 거르기
    private static final int STATE_CODE_LOCK = 1;
    private static final int STATE_TOW_DECODED = 8;
    private static final int STATE_TOW_KNOWN = 16384;
    private static final int STATE_GLO_TOD_DECODED = 128;
    private static final int STATE_GLO_TOD_KNOWN = 32768;
    private static final double MAX_TIME_UNCERTAINTY_NS = 500;
    private static final double MIN_PR_M = 1.8e7;
    private static final double MAX_PR_M = 3e7;
    private static final int MAX_GLONASS_SLOT = 24; // 이보다 크면 슬롯 대신 주파수 번호라 궤도와 짝지을 수 없다
    // 풀이 (PC 실험과 같은 값)
    private static final double MASK_RAD = Math.toRadians(15);
    private static final double REJECT_M = 15;
    private static final int MAX_ITERATIONS = 8;
    private static final double CONVERGED_M = 1e-3;
    private static final double CN0_REF_DBHZ = 35;
    private static final double MIN_SIN_EL = 0.1;
    private static final double TROPO_ZENITH_M = 2.47; // 단순 대류권 모델 2.47/(sin el + 0.0121)
    private static final double MAX_RTCM_AGE_S = 1.5;
    private static final int GEOMEDIAN_ITERATIONS = 200;
    private static final double GEOMEDIAN_CONVERGED_M = 1e-5;
    /** 시스템별 수신기 시계 열 (GPS · QZSS 공통). */
    private static final String CLOCK_SYSTEMS = "GJECR";
    private static final int[] CLOCK_COL = {3, 3, 4, 5, 6};

    /** 측정값 하나. tRxS 는 그 시스템 시각의 수신 주 초 (BeiDou 는 BDT). */
    static final class Measurement {
        final String sat;
        final double tRxS;
        final double prM;
        final double cn0;

        Measurement(String sat, double tRxS, double prM, double cn0) {
            this.sat = sat;
            this.tRxS = tRxS;
            this.prM = prM;
            this.cn0 = cn0;
        }
    }

    /** 같은 시각에 받은 측정값 묶음. gpsTowS 는 RTCM epoch 과 맞출 GPS 주 초. */
    static final class Epoch {
        final double utcS;
        final double gpsTowS;
        final List<Measurement> meas = new ArrayList<>();

        Epoch(double utcS, double gpsTowS) {
            this.utcS = utcS;
            this.gpsTowS = gpsTowS;
        }
    }

    static final class Result {
        double lat;
        double lon;
        /** GT 대비 수평 오차와 동 · 북 성분 [m]. GT 가 없으면 NaN. */
        double errorM = Double.NaN;
        double errorEastM = Double.NaN;
        double errorNorthM = Double.NaN;
        int epochs;
        int usedEpochs;
        double meanSatellites;
        int orbitSatellites;
        long elapsedMs;
    }

    private PhonePositioner() {
    }

    /** 실패하면 IllegalStateException(이유) 을 던진다. gtLat · gtLon 이 null 이면 오차를 계산하지 않는다. */
    static Result run(Iterable<String> rawLines, Iterable<String> navLines, byte[] rtcm, Double gtLat, Double gtLon) {
        long start = System.nanoTime();
        NavDecoder.Result nav = NavDecoder.decode(navLines);
        if (nav.orbits.isEmpty()) throw new IllegalStateException("궤도 메시지에서 궤도를 하나도 얻지 못했습니다");
        RtcmDecoder.Result base = rtcm == null ? new RtcmDecoder.Result() : RtcmDecoder.decode(rtcm);
        List<Epoch> epochs = parseRaw(rawLines);
        if (epochs.isEmpty()) throw new IllegalStateException("원시 측정값이 없습니다");

        double t0 = epochs.get(0).utcS;
        double[] x = base.baseEcef;
        List<double[]> late = new ArrayList<>();
        int satSum = 0;
        for (Epoch ep : epochs) {
            if (x == null) x = bootstrap(nav.orbits, ep.meas);
            if (x == null) continue;
            Map<String, Double> corr = modelCorrections(nav, ep.meas, x);
            corr.putAll(rtcmCorrections(nav.orbits, base, ep.gpsTowS));
            Solution sol = solveEpoch(nav.orbits, ep.meas, corr, x, MASK_RAD);
            if (sol == null) continue;
            x = sol.pos;
            if (ep.utcS >= t0 + WARMUP_S) {
                late.add(sol.pos);
                satSum += sol.satellites;
            }
        }
        if (late.isEmpty()) throw new IllegalStateException("1분 이후에 풀린 위치가 없습니다 (궤도를 아는 위성이 부족)");

        Result r = new Result();
        r.epochs = epochs.size();
        r.usedEpochs = late.size();
        r.meanSatellites = (double) satSum / late.size();
        r.orbitSatellites = nav.orbits.size();
        double[] fin = horizontalGeometricMedian(late);
        double[] llh = Geodesy.toLlh(fin);
        r.lat = llh[0];
        r.lon = llh[1];
        if (gtLat != null && gtLon != null) {
            double[] en = horizontalOffset(gtLat, gtLon, r.lat, r.lon);
            r.errorEastM = en[0];
            r.errorNorthM = en[1];
            r.errorM = Math.hypot(en[0], en[1]);
        }
        r.elapsedMs = (System.nanoTime() - start) / 1_000_000;
        return r;
    }

    /** (lat, lon) 이 기준점 (refLat, refLon) 에서 동 · 북으로 몇 m 떨어졌는지. */
    static double[] horizontalOffset(double refLat, double refLon, double lat, double lon) {
        double[] ref = Geodesy.toEcef(refLat, refLon, 0);
        double[] p = Geodesy.toEcef(lat, lon, 0);
        double[] enu = Geodesy.rotate(Geodesy.enuRotation(ref), Geodesy.sub(p, ref));
        return new double[]{enu[0], enu[1]};
    }

    /** 결과를 화면 문장으로. */
    static String describe(Result r) {
        String s = String.format(Locale.US, "계산 위치 (원시 측정값 + RTCM): %.7f, %.7f", r.lat, r.lon);
        if (!Double.isNaN(r.errorM)) {
            s += String.format(Locale.US, "\nGT 오차 %.2f m (동 %+.2f, 북 %+.2f)", r.errorM, r.errorEastM, r.errorNorthM);
        }
        return s + String.format(Locale.US, "\n계산 %.1f초 · epoch %d개 중 1분 이후 %d개 · 위성 평균 %.1f개 · 궤도 받은 위성 %d개",
                r.elapsedMs / 1000.0, r.epochs, r.usedEpochs, r.meanSatellites, r.orbitSatellites);
    }

    // ---------- 원시 측정값 ----------

    /** GnssLogger Raw 형식 → epoch 목록. 열 위치는 "# Raw,..." 머리줄에서 찾는다. */
    static List<Epoch> parseRaw(Iterable<String> lines) {
        Map<String, Integer> col = new HashMap<>();
        List<Epoch> out = new ArrayList<>();
        Epoch cur = null;
        long curUtc = Long.MIN_VALUE;
        for (String line : lines) {
            if (line.startsWith("# Raw,")) {
                String[] h = line.substring(2).split(",");
                for (int k = 0; k < h.length; k++) col.put(h[k].trim(), k);
                continue;
            }
            if (!line.startsWith("Raw,") || col.isEmpty()) continue;
            String[] c = line.split(",", -1);
            long utc = Long.parseLong(c[col.get("utcTimeMillis")]);
            Measurement m = parseMeasurement(c, col);
            if (utc != curUtc) {
                cur = null;
                curUtc = utc;
            }
            if (m == null) continue;
            if (cur == null) {
                cur = new Epoch(utc / 1000.0, gpsTow(c, col));
                out.add(cur);
            }
            cur.meas.add(m);
        }
        return out;
    }

    private static String cell(String[] c, Map<String, Integer> col, String name) {
        Integer k = col.get(name);
        return k == null || k >= c.length ? "" : c[k].trim();
    }

    private static double gpsTow(String[] c, Map<String, Integer> col) {
        long base = Long.parseLong(cell(c, col, "TimeNanos")) - Long.parseLong(cell(c, col, "FullBiasNanos"));
        double frac = parseDouble(cell(c, col, "TimeOffsetNanos")) - parseDouble(cell(c, col, "BiasNanos"));
        return (Math.floorMod(base, WEEK_NS) + frac) / 1e9;
    }

    private static double parseDouble(String s) {
        return s.isEmpty() ? 0 : Double.parseDouble(s);
    }

    private static Measurement parseMeasurement(String[] c, Map<String, Integer> col) {
        int cons = Integer.parseInt(cell(c, col, "ConstellationType"));
        char sys = cons == 1 ? 'G' : cons == 3 ? 'R' : cons == 4 ? 'J' : cons == 5 ? 'C' : cons == 6 ? 'E' : 0;
        String fullBias = cell(c, col, "FullBiasNanos");
        if (sys == 0 || fullBias.isEmpty()) return null;
        int svid = Integer.parseInt(cell(c, col, "Svid"));
        int state = Integer.parseInt(cell(c, col, "State"));
        int timeKnown = sys == 'R' ? STATE_GLO_TOD_DECODED | STATE_GLO_TOD_KNOWN : STATE_TOW_DECODED | STATE_TOW_KNOWN;
        if ((state & STATE_CODE_LOCK) == 0 || (state & timeKnown) == 0) return null;
        if (parseDouble(cell(c, col, "ReceivedSvTimeUncertaintyNanos")) >= MAX_TIME_UNCERTAINTY_NS) return null;
        if (sys == 'R' && svid > MAX_GLONASS_SLOT) return null;

        long base = Long.parseLong(cell(c, col, "TimeNanos")) - Long.parseLong(fullBias);
        double frac = parseDouble(cell(c, col, "TimeOffsetNanos")) - parseDouble(cell(c, col, "BiasNanos"));
        double recvS = Long.parseLong(cell(c, col, "ReceivedSvTimeNanos")) / 1e9;
        double tRx = (Math.floorMod(base, WEEK_NS) + frac) / 1e9 - (sys == 'C' ? BDT_OFFSET_S : 0);
        double tau;
        if (sys == 'R') {
            // GLONASS 는 모스크바 시각(UTC+3h) 하루 중 초로 받은 시각을 준다
            String leapText = cell(c, col, "LeapSecond");
            int leap = leapText.isEmpty() ? DEFAULT_LEAP_S : Integer.parseInt(leapText);
            double tGlo = (Math.floorMod(base + (long) ((MOSCOW_OFFSET_S - leap) * 1e9), DAY_NS) + frac) / 1e9;
            double v = tGlo - recvS + 43200;
            tau = v - 86400 * Math.floor(v / 86400) - 43200;
        } else {
            tau = Orbit.wrapWeek(tRx - recvS);
        }
        double pr = tau * C;
        if (pr <= MIN_PR_M || pr >= MAX_PR_M) return null;
        String sat = String.format("%c%02d", sys, sys == 'J' ? svid - 192 : svid);
        return new Measurement(sat, tRx, pr, Double.parseDouble(cell(c, col, "Cn0DbHz")));
    }

    // ---------- 보정 ----------

    static Orbit pick(List<Orbit> list, double tS) {
        Orbit best = null;
        double bestDt = Double.MAX_VALUE;
        for (Orbit o : list) {
            double dt = Math.abs(Orbit.wrapWeek(tS - o.toeS));
            if (dt < bestDt) {
                bestDt = dt;
                best = o;
            }
        }
        return best;
    }

    /** 모델 보정값 [m]: 위성 시계 - 군지연 - 전리층(Klobuchar) - 대류권. 의사거리에 더한다. */
    static Map<String, Double> modelCorrections(NavDecoder.Result nav, List<Measurement> meas, double[] x) {
        Map<String, Double> out = new HashMap<>();
        double[] llh = Geodesy.toLlh(x);
        double[][] r = Geodesy.enuRotation(x);
        for (Measurement m : meas) {
            List<Orbit> list = nav.orbits.get(m.sat);
            if (list == null) continue;
            Orbit o = pick(list, m.tRxS);
            double[] g = o.geometricRange(m.tRxS, m.prM, x);
            double[] los = {(g[1] - x[0]) / g[0], (g[2] - x[1]) / g[0], (g[3] - x[2]) / g[0]};
            double[] enu = Geodesy.rotate(r, los);
            double el = Math.asin(enu[2]);
            if (el <= 0) continue;
            double az = Math.atan2(enu[0], enu[1]);
            double iono = nav.klobuchar == null ? 0 : klobucharM(nav.klobuchar, llh[0], llh[1], az, el, m.tRxS);
            out.put(m.sat, C * (g[4] - o.tgdS) - iono - TROPO_ZENITH_M / (Math.sin(el) + 0.0121));
        }
        return out;
    }

    /** Klobuchar 전리층 지연 [m] (IS-GPS-200 20.3.3.5.2.5). */
    static double klobucharM(double[] k, double latDeg, double lonDeg, double az, double el, double towS) {
        double e = el / Math.PI;
        double phu = Math.toRadians(latDeg) / Math.PI;
        double lau = Math.toRadians(lonDeg) / Math.PI;
        double psi = 0.0137 / (e + 0.11) - 0.022;
        double phi = Math.max(-0.416, Math.min(0.416, phu + psi * Math.cos(az)));
        double lam = lau + psi * Math.sin(az) / Math.cos(phi * Math.PI);
        double phm = phi + 0.064 * Math.cos((lam - 1.617) * Math.PI);
        double t = ((43200 * lam + towS) % 86400 + 86400) % 86400;
        double f = 1 + 16 * Math.pow(0.53 - e, 3);
        double amp = 0, per = 0;
        for (int n = 0; n < 4; n++) {
            amp += k[n] * Math.pow(phm, n);
            per += k[4 + n] * Math.pow(phm, n);
        }
        amp = Math.max(amp, 0);
        per = Math.max(per, 72000);
        double xx = 2 * Math.PI * (t - 50400) / per;
        double day = Math.abs(xx) < 1.57 ? amp * (1 - xx * xx / 2 + Math.pow(xx, 4) / 24) : 0;
        return C * f * (5e-9 + day);
    }

    /** 기준국 보정값 [m] = 기준국에서 위성까지 기하 거리 - 기준국 의사거리 (가장 가까운 RTCM epoch). */
    static Map<String, Double> rtcmCorrections(Map<String, List<Orbit>> orbits, RtcmDecoder.Result base, double gpsTowS) {
        Map<String, Double> out = new HashMap<>();
        if (base.baseEcef == null || base.observations.isEmpty()) return out;
        Double lo = base.observations.floorKey(gpsTowS);
        Double hi = base.observations.ceilingKey(gpsTowS);
        Double tb = lo == null ? hi : hi == null ? lo : (gpsTowS - lo <= hi - gpsTowS ? lo : hi);
        if (tb == null || Math.abs(tb - gpsTowS) > MAX_RTCM_AGE_S) return out;
        for (Map.Entry<String, Double> ob : base.observations.get(tb).entrySet()) {
            List<Orbit> list = orbits.get(ob.getKey());
            if (list == null) continue;
            double rho = pick(list, tb).geometricRange(tb, ob.getValue(), base.baseEcef)[0];
            out.put(ob.getKey(), rho - ob.getValue());
        }
        return out;
    }

    // ---------- epoch 풀이 ----------

    static final class Solution {
        final double[] pos;
        final int satellites;

        Solution(double[] pos, int satellites) {
            this.pos = pos;
            this.satellites = satellites;
        }
    }

    /** 위치를 모를 때 첫 위치: 위성 시계만 보정하고 고도각 마스크 없이 지구 중심 근처에서 푼다. */
    private static double[] bootstrap(Map<String, List<Orbit>> orbits, List<Measurement> meas) {
        Map<String, Double> corr = new HashMap<>();
        for (Measurement m : meas) {
            List<Orbit> list = orbits.get(m.sat);
            if (list != null) corr.put(m.sat, C * pick(list, m.tRxS).position(m.tRxS - m.prM / C)[3]);
        }
        Solution s = solveEpoch(orbits, meas, corr, new double[]{1, 1, 1}, -Math.PI / 2);
        return s == null ? null : s.pos;
    }

    /**
     * 가중 최소제곱: 위치 3 + 시스템별 시계. 첫 반복 뒤 고도각 마스크를 적용하고,
     * 4번째 반복부터 잔차가 REJECT_M 을 넘는 위성을 하나씩 뺀다. 위성이 모자라면 null.
     */
    static Solution solveEpoch(Map<String, List<Orbit>> orbits, List<Measurement> meas, Map<String, Double> corr,
                               double[] x0, double maskRad) {
        double[] x = {x0[0], x0[1], x0[2], 0, 0, 0, 0};
        List<Measurement> use = new ArrayList<>();
        for (Measurement m : meas) {
            if (corr.containsKey(m.sat) && orbits.containsKey(m.sat) && CLOCK_SYSTEMS.indexOf(m.sat.charAt(0)) >= 0) use.add(m);
        }
        int n = 0;
        for (int it = 0; it < MAX_ITERATIONS; it++) {
            double[] pos = {x[0], x[1], x[2]};
            double[][] r = Geodesy.enuRotation(pos);
            List<double[]> rows = new ArrayList<>();
            List<Measurement> kept = new ArrayList<>();
            boolean[] clockUsed = new boolean[7];
            for (Measurement m : use) {
                double[] g = pick(orbits.get(m.sat), m.tRxS).geometricRange(m.tRxS, m.prM, pos);
                double[] los = {(g[1] - pos[0]) / g[0], (g[2] - pos[1]) / g[0], (g[3] - pos[2]) / g[0]};
                double el = Math.asin(Geodesy.dot(r[2], los));
                if (it > 0 && el < maskRad) continue;
                int cc = CLOCK_COL[CLOCK_SYSTEMS.indexOf(m.sat.charAt(0))];
                double[] row = new double[9]; // H 7열 + 잔차 + 가중치
                row[0] = -los[0];
                row[1] = -los[1];
                row[2] = -los[2];
                row[cc] = 1;
                row[7] = m.prM + corr.get(m.sat) - (g[0] + x[cc]);
                row[8] = Math.pow(Math.max(Math.sin(el), MIN_SIN_EL), 2) * Math.pow(10, (m.cn0 - CN0_REF_DBHZ) / 10);
                clockUsed[cc] = true;
                rows.add(row);
                kept.add(m);
            }
            int[] cols = activeColumns(clockUsed);
            n = rows.size();
            if (n < cols.length + 2) return null;
            if (it >= 3) {
                int worst = 0;
                for (int k = 1; k < n; k++) if (Math.abs(rows.get(k)[7]) > Math.abs(rows.get(worst)[7])) worst = k;
                if (Math.abs(rows.get(worst)[7]) > REJECT_M) {
                    use.remove(kept.get(worst));
                    continue;
                }
            }
            double[] dx = weightedLeastSquares(rows, cols);
            if (dx == null) return null;
            for (int k = 0; k < cols.length; k++) x[cols[k]] += dx[k];
            if (Math.sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]) < CONVERGED_M && it >= 3) break;
        }
        return new Solution(new double[]{x[0], x[1], x[2]}, n);
    }

    private static int[] activeColumns(boolean[] clockUsed) {
        int[] tmp = new int[7];
        int k = 0;
        tmp[k++] = 0;
        tmp[k++] = 1;
        tmp[k++] = 2;
        for (int c = 3; c < 7; c++) if (clockUsed[c]) tmp[k++] = c;
        return Arrays.copyOf(tmp, k);
    }

    /** 정규방정식 (HᵀWH) dx = HᵀWv 를 부분 피벗 가우스 소거로 푼다. 특이하면 null. */
    private static double[] weightedLeastSquares(List<double[]> rows, int[] cols) {
        int m = cols.length;
        double[][] a = new double[m][m + 1];
        for (double[] row : rows) {
            double w = row[8];
            for (int i = 0; i < m; i++) {
                for (int j = 0; j < m; j++) a[i][j] += row[cols[i]] * w * row[cols[j]];
                a[i][m] += row[cols[i]] * w * row[7];
            }
        }
        for (int c = 0; c < m; c++) {
            int p = c;
            for (int r = c + 1; r < m; r++) if (Math.abs(a[r][c]) > Math.abs(a[p][c])) p = r;
            if (Math.abs(a[p][c]) < 1e-12) return null;
            double[] t = a[c];
            a[c] = a[p];
            a[p] = t;
            for (int r = 0; r < m; r++) {
                if (r == c) continue;
                double f = a[r][c] / a[c][c];
                for (int j = c; j <= m; j++) a[r][j] -= f * a[c][j];
            }
        }
        double[] dx = new double[m];
        for (int i = 0; i < m; i++) dx[i] = a[i][m] / a[i][i];
        return dx;
    }

    // ---------- 최종 위치 ----------

    /** 위치들의 수평 기하 중앙값(Weiszfeld). 높이는 중앙값. 첫 위치의 동 · 북 · 위 평면에서 계산한다. */
    static double[] horizontalGeometricMedian(List<double[]> ecef) {
        double[] ref = ecef.get(0);
        double[][] r = Geodesy.enuRotation(ref);
        int n = ecef.size();
        double[][] p = new double[n][];
        double[] ups = new double[n];
        double ce = 0, cn = 0;
        for (int k = 0; k < n; k++) {
            p[k] = Geodesy.rotate(r, Geodesy.sub(ecef.get(k), ref));
            ups[k] = p[k][2];
            ce += p[k][0] / n;
            cn += p[k][1] / n;
        }
        for (int it = 0; it < GEOMEDIAN_ITERATIONS; it++) {
            double se = 0, sn = 0, sw = 0;
            for (double[] q : p) {
                double d = Math.max(Math.hypot(q[0] - ce, q[1] - cn), 1e-6);
                se += q[0] / d;
                sn += q[1] / d;
                sw += 1 / d;
            }
            double ne = se / sw, nn = sn / sw;
            boolean done = Math.hypot(ne - ce, nn - cn) < GEOMEDIAN_CONVERGED_M;
            ce = ne;
            cn = nn;
            if (done) break;
        }
        Arrays.sort(ups);
        double up = ups[n / 2];
        // ENU → ECEF: 회전의 전치를 곱한다
        return new double[]{
                ref[0] + r[0][0] * ce + r[1][0] * cn + r[2][0] * up,
                ref[1] + r[0][1] * ce + r[1][1] * cn + r[2][1] * up,
                ref[2] + r[0][2] * ce + r[1][2] * cn + r[2][2] * up};
    }
}
