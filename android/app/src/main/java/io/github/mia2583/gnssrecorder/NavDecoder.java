package io.github.mia2583.gnssrecorder;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * 휴대폰이 받은 궤도 메시지(nav_*.txt 의 Nav 줄)에서 방송 궤도와 Klobuchar 전리층 계수를 꺼낸다.
 * 필드 배치: IS-GPS-200 20.3.3, Galileo OS SIS ICD 4.3.5, BeiDou ICD B1I 5.2.4, GLONASS ICD 4.4.
 * 비트 배치는 안드로이드 GnssNavigationMessage 형식을 따른다 (실제 기록으로 확인한 차이는 메서드 주석에 적었다).
 */
final class NavDecoder {
    private static final int TYPE_GPS_L1CA = 0x0101;
    private static final int TYPE_GLO_L1CA = 0x0301;
    private static final int TYPE_BDS_D1 = 0x0501;
    private static final int TYPE_GAL_INAV = 0x0601;
    private static final int STATUS_PARITY_PASSED = 1;
    private static final int[] GPS_PREAMBLE = {1, 0, 0, 0, 1, 0, 1, 1};
    private static final int[] BDS_PREAMBLE = {1, 1, 1, 0, 0, 0, 1, 0, 0, 1, 0};
    private static final Set<Integer> BDS_GEO_PRN = Set.of(1, 2, 3, 4, 5, 59, 60, 61, 62, 63);
    private static final int GPS_IONO_PAGE_SV_ID = 56; // 부프레임 4 페이지 18
    // 궤도 값이 말이 되는지 거르는 범위 (MEO~GEO 의 sqrt(A), 이심률)
    private static final double MIN_SQRT_A = 4000;
    private static final double MAX_SQRT_A = 7000;
    private static final double MAX_ECCENTRICITY = 0.1;
    private static final double GLO_STRINGS_WINDOW_S = 10; // 문자열 1~4 가 한 프레임에서 왔다고 볼 시간
    private static final int LEAP_S = 18;
    private static final long GPS_EPOCH_UNIX_S = 315964800L;
    private static final double DAY_S = 86400;
    private static final double MOSCOW_OFFSET_S = 10800;
    private static final double PI = Math.PI;

    /** 해석 결과: 위성("G07" 등)별 궤도 목록, Klobuchar 계수 {α0..α3, β0..β3} (없으면 null). */
    static final class Result {
        final Map<String, List<Orbit>> orbits = new HashMap<>();
        double[] klobuchar;
    }

    private NavDecoder() {
    }

    static Result decode(Iterable<String> lines) {
        Result out = new Result();
        Map<Integer, Map<Integer, Bits>> gps = new HashMap<>();
        Map<Integer, Map<Integer, Bits>> gal = new HashMap<>();
        Map<Integer, Map<Integer, Bits>> bds = new HashMap<>();
        Map<Integer, Map<Integer, Bits>> glo = new HashMap<>();
        Map<Integer, Map<Integer, Double>> gloSeen = new HashMap<>();
        for (String line : lines) {
            if (!line.startsWith("Nav,")) continue;
            String[] p = line.split(",");
            if (p.length < 8) continue;
            int svid = Integer.parseInt(p[2]);
            int type = Integer.parseInt(p[3]);
            int status = Integer.parseInt(p[4]);
            int sub = Integer.parseInt(p[6]);
            int[] data = new int[p.length - 7];
            for (int k = 0; k < data.length; k++) data[k] = Integer.parseInt(p[7 + k]) & 0xFF;
            if (status != STATUS_PARITY_PASSED) continue;
            if (type == TYPE_GPS_L1CA && sub >= 1 && sub <= 4) {
                Bits b = gpsDataBits(data);
                if (b == null) continue;
                if (sub == 4) {
                    if (out.klobuchar == null) out.klobuchar = gpsKlobuchar(b);
                    continue;
                }
                Map<Integer, Bits> sf = put(gps, svid, sub, b);
                if (sf.size() == 3) add(out, String.format("G%02d", svid), gpsOrbit(sf));
            } else if (type == TYPE_GAL_INAV) {
                Bits w = galWord(data);
                if (w == null) continue;
                int wordType = (int) w.u(0, 6);
                if (wordType < 1 || wordType > 5) continue;
                Map<Integer, Bits> ws = put(gal, svid, wordType, w);
                if (ws.containsKey(1) && ws.containsKey(2) && ws.containsKey(3) && ws.containsKey(4)) {
                    add(out, String.format("E%02d", svid), galOrbit(ws));
                }
            } else if (type == TYPE_BDS_D1 && sub >= 1 && sub <= 3) {
                Bits b = bdsInfoBits(data);
                if (b == null || b.u(15, 3) != sub) continue; // FraID 가 부프레임 번호와 맞아야 한다
                Map<Integer, Bits> sf = put(bds, svid, sub, b);
                if (sf.size() == 3) add(out, String.format("C%02d", svid), bdsOrbit(sf, BDS_GEO_PRN.contains(svid)));
            } else if (type == TYPE_GLO_L1CA) {
                Bits b = gloString(data);
                int m = (int) b.u(1, 4);
                if (m < 1 || m > 4) continue;
                double unixS = Long.parseLong(p[1]) / 1000.0;
                Map<Integer, Bits> st = put(glo, svid, m, b);
                Map<Integer, Double> seen = gloSeen.computeIfAbsent(svid, k -> new HashMap<>());
                seen.put(m, unixS);
                if (st.size() == 4) {
                    double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
                    for (double s : seen.values()) {
                        lo = Math.min(lo, s);
                        hi = Math.max(hi, s);
                    }
                    if (hi - lo < GLO_STRINGS_WINDOW_S) addGlonass(out, String.format("R%02d", svid), gloOrbit(st, unixS));
                }
            }
        }
        return out;
    }

    private static Map<Integer, Bits> put(Map<Integer, Map<Integer, Bits>> m, int svid, int key, Bits b) {
        Map<Integer, Bits> inner = m.computeIfAbsent(svid, k -> new HashMap<>());
        inner.put(key, b);
        return inner;
    }

    private static void add(Result out, String sat, Orbit o) {
        if (o == null || o.sqrtA <= MIN_SQRT_A || o.sqrtA >= MAX_SQRT_A || o.e < 0 || o.e >= MAX_ECCENTRICITY) return;
        List<Orbit> list = out.orbits.computeIfAbsent(sat, k -> new ArrayList<>());
        for (Orbit x : list) if (x.toeS == o.toeS && x.iode == o.iode) return;
        list.add(o);
    }

    private static void addGlonass(Result out, String sat, Orbit o) {
        if (o == null) return;
        List<Orbit> list = out.orbits.computeIfAbsent(sat, k -> new ArrayList<>());
        for (Orbit x : list) if (x.toeS == o.toeS) return;
        list.add(o);
    }

    // ---------- GPS LNAV ----------

    // IS-GPS-200 표 20-XIV 패리티 식: {앞 워드 비트(29 또는 30), 데이터 비트 번호...}
    private static final int[][] GPS_PARITY = {
            {29, 1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23},
            {30, 2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24},
            {29, 1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22},
            {30, 2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23},
            {30, 1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24},
            {29, 3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24}};

    /**
     * 워드 하나의 데이터 24비트. 앞 워드 비트(D29*, D30*)를 모르므로 패리티가 맞는 가정을 찾는다.
     * 칩셋에 따라 데이터 반전(D30*)을 이미 풀어 주기도 해서, 반전하지 않는 경우도 시험한다. 없으면 null.
     */
    static int[] gpsWord(long w) {
        int[] raw = new int[30];
        for (int k = 0; k < 30; k++) raw[k] = (int) ((w >> (29 - k)) & 1);
        for (int flip = 1; flip >= 0; flip--) {
            for (int d29 = 0; d29 <= 1; d29++) {
                for (int d30 = 0; d30 <= 1; d30++) {
                    int[] d = new int[24];
                    for (int k = 0; k < 24; k++) d[k] = raw[k] ^ (d30 & flip);
                    boolean ok = true;
                    for (int j = 0; j < 6 && ok; j++) {
                        int par = GPS_PARITY[j][0] == 29 ? d29 : d30;
                        for (int k = 1; k < GPS_PARITY[j].length; k++) par ^= d[GPS_PARITY[j][k] - 1];
                        ok = par == raw[24 + j];
                    }
                    if (ok) return d;
                }
            }
        }
        return null;
    }

    /** 40바이트 = 4바이트 × 10 워드 (각 아래 30비트). 데이터 240비트, 패리티가 틀린 워드가 있으면 null. */
    static Bits gpsDataBits(int[] data) {
        if (data.length < 40) return null;
        int[] out = new int[240];
        for (int k = 0; k < 10; k++) {
            int[] d = gpsWord(word30(data, k));
            if (d == null) return null;
            System.arraycopy(d, 0, out, 24 * k, 24);
        }
        for (int k = 0; k < GPS_PREAMBLE.length; k++) if (out[k] != GPS_PREAMBLE[k]) return null;
        return new Bits(out);
    }

    private static long word30(int[] data, int k) {
        long v = 0;
        for (int j = 0; j < 4; j++) v = (v << 8) | data[4 * k + j];
        return v & 0x3FFFFFFFL;
    }

    private static Orbit gpsOrbit(Map<Integer, Bits> sf) {
        Bits s1 = sf.get(1), s2 = sf.get(2), s3 = sf.get(3);
        int iode = (int) s2.u(48, 8);
        if (iode != s3.u(216, 8) || s1.u(168, 8) != iode) return null; // IODC 하위 8비트 = IODE 여야 한 묶음
        if (s1.u(64, 6) != 0) return null; // health
        Orbit o = new Orbit('G', iode, s2.u(216, 16) * 16.0, s1.u(176, 16) * 16.0);
        o.tgdS = s1.i(160, 8) * Math.pow(2, -31);
        o.af2 = s1.i(192, 8) * Math.pow(2, -55);
        o.af1 = s1.i(200, 16) * Math.pow(2, -43);
        o.af0 = s1.i(216, 22) * Math.pow(2, -31);
        o.crs = s2.i(56, 16) * Math.pow(2, -5);
        o.dn = s2.i(72, 16) * Math.pow(2, -43) * PI;
        o.m0 = s2.i(88, 32) * Math.pow(2, -31) * PI;
        o.cuc = s2.i(120, 16) * Math.pow(2, -29);
        o.e = s2.u(136, 32) * Math.pow(2, -33);
        o.cus = s2.i(168, 16) * Math.pow(2, -29);
        o.sqrtA = s2.u(184, 32) * Math.pow(2, -19);
        o.cic = s3.i(48, 16) * Math.pow(2, -29);
        o.omega0 = s3.i(64, 32) * Math.pow(2, -31) * PI;
        o.cis = s3.i(96, 16) * Math.pow(2, -29);
        o.i0 = s3.i(112, 32) * Math.pow(2, -31) * PI;
        o.crc = s3.i(144, 16) * Math.pow(2, -5);
        o.w = s3.i(160, 32) * Math.pow(2, -31) * PI;
        o.omegaDot = s3.i(192, 24) * Math.pow(2, -43) * PI;
        o.iDot = s3.i(224, 14) * Math.pow(2, -43) * PI;
        return o;
    }

    /** 부프레임 4 페이지 18 이면 {α0..α3, β0..β3}, 아니면 null. */
    private static double[] gpsKlobuchar(Bits b) {
        if (b.u(50, 6) != GPS_IONO_PAGE_SV_ID) return null;
        return new double[]{
                b.i(56, 8) * Math.pow(2, -30), b.i(64, 8) * Math.pow(2, -27),
                b.i(72, 8) * Math.pow(2, -24), b.i(80, 8) * Math.pow(2, -24),
                b.i(88, 8) * Math.pow(2, 11), b.i(96, 8) * Math.pow(2, 14),
                b.i(104, 8) * Math.pow(2, 16), b.i(112, 8) * Math.pow(2, 16)};
    }

    // ---------- Galileo I/NAV ----------

    /** 29바이트 = 짝수 페이지 114비트 + 홀수 페이지 114비트. 워드 128비트 = 짝수 데이터 112 + 홀수 데이터 16. */
    static Bits galWord(int[] data) {
        int[] b = byteBits(data);
        if (b.length < 132 || b[0] != 0 || b[114] != 1 || b[1] != 0 || b[115] != 0) return null; // 짝/홀 순서, 알람 페이지 아님
        int[] w = new int[128];
        System.arraycopy(b, 2, w, 0, 112);
        System.arraycopy(b, 116, w, 112, 16);
        return new Bits(w);
    }

    private static Orbit galOrbit(Map<Integer, Bits> ws) {
        Bits w1 = ws.get(1), w2 = ws.get(2), w3 = ws.get(3), w4 = ws.get(4);
        int iod = (int) w1.u(6, 10);
        if (w2.u(6, 10) != iod || w3.u(6, 10) != iod || w4.u(6, 10) != iod) return null; // IODnav 가 같아야 한 묶음
        Bits w5 = ws.get(5);
        // 워드 5: E1-B 신호 상태(2비트) · 데이터 유효(1비트). 없으면 정상으로 본다
        if (w5 != null && (w5.u(69, 2) != 0 || w5.u(72, 1) != 0)) return null;
        Orbit o = new Orbit('E', iod, w1.u(16, 14) * 60.0, w4.u(54, 14) * 60.0);
        o.m0 = w1.i(30, 32) * Math.pow(2, -31) * PI;
        o.e = w1.u(62, 32) * Math.pow(2, -33);
        o.sqrtA = w1.u(94, 32) * Math.pow(2, -19);
        o.omega0 = w2.i(16, 32) * Math.pow(2, -31) * PI;
        o.i0 = w2.i(48, 32) * Math.pow(2, -31) * PI;
        o.w = w2.i(80, 32) * Math.pow(2, -31) * PI;
        o.iDot = w2.i(112, 14) * Math.pow(2, -43) * PI;
        o.omegaDot = w3.i(16, 24) * Math.pow(2, -43) * PI;
        o.dn = w3.i(40, 16) * Math.pow(2, -43) * PI;
        o.cuc = w3.i(56, 16) * Math.pow(2, -29);
        o.cus = w3.i(72, 16) * Math.pow(2, -29);
        o.crc = w3.i(88, 16) * Math.pow(2, -5);
        o.crs = w3.i(104, 16) * Math.pow(2, -5);
        o.cic = w4.i(22, 16) * Math.pow(2, -29);
        o.cis = w4.i(38, 16) * Math.pow(2, -29);
        o.af0 = w4.i(68, 31) * Math.pow(2, -34);
        o.af1 = w4.i(99, 21) * Math.pow(2, -46);
        o.af2 = w4.i(120, 6) * Math.pow(2, -59);
        o.tgdS = w5 == null ? 0 : w5.i(57, 10) * Math.pow(2, -32);
        return o;
    }

    // ---------- BeiDou D1 ----------

    /** 안드로이드는 BCH 섞임을 푼 워드를 준다: 워드 1 은 앞 26비트, 워드 2~10 은 앞 22비트가 정보 (실제 기록으로 확인). */
    static Bits bdsInfoBits(int[] data) {
        if (data.length < 40) return null;
        int[] out = new int[26 + 9 * 22];
        int n = 0;
        for (int k = 0; k < 10; k++) {
            long w = word30(data, k);
            int bits = k == 0 ? 26 : 22;
            for (int j = 0; j < bits; j++) out[n++] = (int) ((w >> (29 - j)) & 1);
        }
        for (int k = 0; k < BDS_PREAMBLE.length; k++) if (out[k] != BDS_PREAMBLE[k]) return null;
        return new Bits(out);
    }

    private static Orbit bdsOrbit(Map<Integer, Bits> sf, boolean isGeo) {
        Bits s1 = sf.get(1), s2 = sf.get(2), s3 = sf.get(3);
        if (s1.u(38, 1) != 0) return null; // SatH1
        double toe = ((s2.u(222, 2) << 15) | s3.u(38, 15)) * 8.0;
        Orbit o = new Orbit('C', (int) s1.u(219, 5), toe, s1.u(61, 17) * 8.0);
        o.isBdsGeo = isGeo;
        o.tgdS = s1.i(78, 10) * 1e-10;
        o.af2 = s1.i(162, 11) * Math.pow(2, -66);
        o.af0 = s1.i(173, 24) * Math.pow(2, -33);
        o.af1 = s1.i(197, 22) * Math.pow(2, -50);
        o.dn = s2.i(38, 16) * Math.pow(2, -43) * PI;
        o.cuc = s2.i(54, 18) * Math.pow(2, -31);
        o.m0 = s2.i(72, 32) * Math.pow(2, -31) * PI;
        o.e = s2.u(104, 32) * Math.pow(2, -33);
        o.cus = s2.i(136, 18) * Math.pow(2, -31);
        o.crc = s2.i(154, 18) * Math.pow(2, -6);
        o.crs = s2.i(172, 18) * Math.pow(2, -6);
        o.sqrtA = s2.u(190, 32) * Math.pow(2, -19);
        o.i0 = s3.i(53, 32) * Math.pow(2, -31) * PI;
        o.cic = s3.i(85, 18) * Math.pow(2, -31);
        o.omegaDot = s3.i(103, 24) * Math.pow(2, -43) * PI;
        o.cis = s3.i(127, 18) * Math.pow(2, -31);
        o.iDot = s3.i(145, 14) * Math.pow(2, -43) * PI;
        o.omega0 = s3.i(159, 32) * Math.pow(2, -31) * PI;
        o.w = s3.i(191, 32) * Math.pow(2, -31) * PI;
        return o;
    }

    // ---------- GLONASS ----------

    /** 85비트 문자열이 11바이트(88비트) 칸에 오른쪽 정렬돼 있다: 앞 3비트를 버린다 (실제 기록으로 확인). */
    static Bits gloString(int[] data) {
        int[] b = byteBits(data);
        int[] s = new int[Math.max(0, b.length - 3)];
        System.arraycopy(b, 3, s, 0, s.length);
        return new Bits(s);
    }

    private static long signMagnitude(long v, int n) {
        long mag = v & ((1L << (n - 1)) - 1);
        return (v >> (n - 1)) != 0 ? -mag : mag;
    }

    private static Orbit gloOrbit(Map<Integer, Bits> st, double msgUnixS) {
        Bits s1 = st.get(1), s2 = st.get(2), s3 = st.get(3), s4 = st.get(4);
        if (s2.u(5, 1) != 0) return null; // Bn 최상위 비트 = 이상
        // tb: 모스크바 시각(UTC+3h) 하루 중 15분 단위 → 메시지 시각에 가장 가까운 GPS 주 초
        double msgTow = ((msgUnixS + LEAP_S - GPS_EPOCH_UNIX_S) % Orbit.WEEK_S + Orbit.WEEK_S) % Orbit.WEEK_S;
        double tod = s2.u(9, 7) * 900.0 - MOSCOW_OFFSET_S + LEAP_S;
        double day = Math.floor(msgTow / DAY_S);
        double best = 0, bestDiff = Double.MAX_VALUE;
        for (int k = -1; k <= 1; k++) {
            double cand = (day + k) * DAY_S + tod;
            if (Math.abs(cand - msgTow) < bestDiff) {
                bestDiff = Math.abs(cand - msgTow);
                best = cand;
            }
        }
        double toe = (best % Orbit.WEEK_S + Orbit.WEEK_S) % Orbit.WEEK_S;
        Orbit o = new Orbit('R', (int) s2.u(9, 7), toe, toe);
        Bits[] xyz = {s1, s2, s3};
        o.gloState = new double[6];
        o.gloAcc = new double[3];
        for (int k = 0; k < 3; k++) {
            o.gloState[k] = signMagnitude(xyz[k].u(50, 27), 27) * Math.pow(2, -11) * 1e3;
            o.gloState[3 + k] = signMagnitude(xyz[k].u(21, 24), 24) * Math.pow(2, -20) * 1e3;
            o.gloAcc[k] = signMagnitude(xyz[k].u(45, 5), 5) * Math.pow(2, -30) * 1e3;
        }
        o.gammaN = signMagnitude(s3.u(6, 11), 11) * Math.pow(2, -40);
        o.tauN = signMagnitude(s4.u(5, 22), 22) * Math.pow(2, -30);
        return o;
    }

    // ---------- 비트 ----------

    static int[] byteBits(int[] data) {
        int[] b = new int[data.length * 8];
        for (int i = 0; i < data.length; i++) for (int k = 0; k < 8; k++) b[8 * i + k] = (data[i] >> (7 - k)) & 1;
        return b;
    }

    /** MSB 우선 비트 열에서 부호 없는 · 2의 보수 정수를 읽는다. */
    static final class Bits {
        private final int[] b;

        Bits(int[] b) {
            this.b = b;
        }

        long u(int pos, int n) {
            long v = 0;
            for (int k = 0; k < n; k++) v = (v << 1) | b[pos + k];
            return v;
        }

        long i(int pos, int n) {
            long v = u(pos, n);
            return (v >> (n - 1)) != 0 ? v - (1L << n) : v;
        }
    }
}
