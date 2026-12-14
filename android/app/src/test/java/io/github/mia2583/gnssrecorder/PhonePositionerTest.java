package io.github.mia2583.gnssrecorder;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import org.junit.Test;

/**
 * 종료 후 위치 계산 검증.
 * 정상: 실제 녹화의 RTCM 1005 기준국 좌표, 합성 위성으로 수신기 위치 · 시계 복원, 기하 중앙값
 * 경계: 이상값 하나가 섞인 위치 묶음, 위성 부족
 */
public class PhonePositionerTest {
    private static final double LAT = 37.4844621, LON = 127.1165006;

    private static byte[] hex(String s) {
        byte[] out = new byte[s.length() / 2];
        for (int k = 0; k < out.length; k++) out[k] = (byte) Integer.parseInt(s.substring(2 * k, 2 * k + 2), 16);
        return out;
    }

    @Test
    public void 녹화된_RTCM_1005에서_기준국_좌표를_읽는다() {
        // 2026-12-14 옥상 녹화의 첫 1005 메시지. 기대값은 Python 으로 따로 푼 값
        RtcmDecoder.Result r = RtcmDecoder.decode(hex("d300133ede8e0378e154fa0209688fd36c48fce3d971cc4d84"));
        assertNotNull(r.baseEcef);
        assertEquals(-3057929.5742, r.baseEcef[0], 1e-4);
        assertEquals(4040896.1900, r.baseEcef[1], 1e-4);
        assertEquals(3860252.9137, r.baseEcef[2], 1e-4);
    }

    /** 반지름 26560 km 원궤도 GPS 위성. 시계 오차 0. */
    private static Orbit circular(double raanDeg, double m0Deg) {
        Orbit o = new Orbit('G', 1, 0, 0);
        o.sqrtA = Math.sqrt(26560e3);
        o.i0 = Math.toRadians(55);
        o.omega0 = Math.toRadians(raanDeg);
        o.m0 = Math.toRadians(m0Deg);
        return o;
    }

    @Test
    public void 합성_위성의_의사거리로_수신기_위치를_복원한다() {
        double[] truth = Geodesy.toEcef(LAT, LON, 50);
        double clockM = 1234.5;
        double tRx = 100;
        Map<String, List<Orbit>> orbits = new HashMap<>();
        List<PhonePositioner.Measurement> meas = new ArrayList<>();
        Map<String, Double> corr = new HashMap<>();
        double[][] r = Geodesy.enuRotation(truth);
        for (int k = 0; k < 48; k++) { // 궤도면 6 × 위성 8
            Orbit o = circular(60 * (k / 8), 45 * (k % 8) + 15 * (k / 8));
            double pr = 2.2e7;
            for (int it = 0; it < 5; it++) pr = o.geometricRange(tRx, pr, truth)[0] + clockM;
            double[] g = o.geometricRange(tRx, pr, truth);
            double up = Geodesy.rotate(r, Geodesy.sub(new double[]{g[1], g[2], g[3]}, truth))[2];
            if (up < 0.3 * g[0]) continue; // 지평선 위 위성만 (약 17° 이상)
            String sat = "G" + (k + 1);
            orbits.put(sat, List.of(o));
            meas.add(new PhonePositioner.Measurement(sat, tRx, pr, 40));
            corr.put(sat, 0.0);
        }
        assertTrue("보이는 위성 " + meas.size(), meas.size() >= 6);

        double[] start = Geodesy.toEcef(LAT + 0.01, LON - 0.01, 0);
        PhonePositioner.Solution s = PhonePositioner.solveEpoch(orbits, meas, corr, start, Math.toRadians(15));
        assertNotNull(s);
        assertEquals(0, Geodesy.norm(Geodesy.sub(s.pos, truth)), 1e-3);

        // 위성이 너무 적으면 풀지 않는다
        assertNull(PhonePositioner.solveEpoch(orbits, meas.subList(0, 4), corr, start, Math.toRadians(15)));
    }

    @Test
    public void 기하_중앙값은_이상값_하나에_끌려가지_않는다() {
        List<double[]> pts = new ArrayList<>();
        double[][] ne = {{0, 0}, {1, 0}, {0, 1}, {1, 1}, {0.5, 0.5}, {100, 100}};
        for (double[] p : ne) pts.add(Geodesy.toEcef(LAT + p[0] * 1e-5, LON + p[1] * 1e-5, 30));
        double[] m = Geodesy.toLlh(PhonePositioner.horizontalGeometricMedian(pts));
        double[] off = PhonePositioner.horizontalOffset(LAT + 0.5e-5, LON + 0.5e-5, m[0], m[1]);
        assertTrue("중앙값이 이상값 쪽으로 " + Math.hypot(off[0], off[1]) + " m", Math.hypot(off[0], off[1]) < 0.3);
    }

    @Test
    public void 수평_오차는_동쪽과_북쪽_성분으로_나뉜다() {
        double[] off = PhonePositioner.horizontalOffset(LAT, LON, LAT + 1e-5, LON);
        assertEquals(0, off[0], 1e-3);
        assertEquals(1.109, off[1], 0.01); // 위도 1e-5° ≈ 1.11 m
    }
}
