package io.github.mia2583.gnssrecorder;

/**
 * 위성 하나의 방송 궤도와, 그 궤도로 계산한 위성 위치 · 시계.
 * 각도는 rad, 시각은 그 시스템의 주 초 [s] (GLONASS 기준 시각은 GPS 주 초로 바꿔 둔다).
 * 공식: IS-GPS-200 표 20-IV, BeiDou ICD B1I 5.2.4.12 (GEO), GLONASS ICD A.3.1.2 (RK4 적분).
 */
final class Orbit {
    static final double C_MPS = 299792458.0;
    static final double WEEK_S = 604800.0;
    static final double EARTH_RATE_RADPS = 7.2921151467e-5;
    private static final double MU_GPS = 3.986005e14;
    private static final double MU_GAL_BDS = 3.986004418e14;
    private static final double REL_F = -4.442807633e-10;
    private static final double BDS_GEO_TILT_RAD = Math.toRadians(-5);
    // GLONASS PZ-90 상수 (ICD 3.1.1)
    private static final double MU_GLO = 3.9860044e14;
    private static final double J2_GLO = 1.0826257e-3;
    private static final double RE_GLO_M = 6378136.0;
    private static final double RATE_GLO_RADPS = 7.292115e-5;
    private static final double GLO_STEP_S = 60.0;
    private static final int KEPLER_ITERATIONS = 10;

    /** 위성 시스템 문자: G, E, C, R, J. */
    final char system;
    final int iode;
    final double toeS;
    final double tocS;
    // Kepler 요소
    double sqrtA, e, m0, dn, omega0, omegaDot, i0, iDot, w, cuc, cus, crc, crs, cic, cis;
    double af0, af1, af2;
    /** 단일 주파수 군지연 [s]: GPS TGD, Galileo BGD(E1,E5b), BeiDou TGD1. */
    double tgdS;
    boolean isBdsGeo;
    // GLONASS: 기준 시각의 위치 · 속도 · 일월 가속도 [m, m/s, m/s²], 시계
    double[] gloState;
    double[] gloAcc;
    double tauN;
    double gammaN;

    Orbit(char system, int iode, double toeS, double tocS) {
        this.system = system;
        this.iode = iode;
        this.toeS = toeS;
        this.tocS = tocS;
    }

    /** 주 경계를 넘는 시각 차 [-반 주, 반 주). */
    static double wrapWeek(double dtS) {
        double x = (dtS + WEEK_S / 2) % WEEK_S;
        if (x < 0) x += WEEK_S;
        return x - WEEK_S / 2;
    }

    /** 송신 시각 t 의 위성 ECEF 위치 [m] 와 위성 시계 오차 [s]. 반환 {x, y, z, dts}. */
    double[] position(double tS) {
        return system == 'R' ? glonassPosition(tS) : keplerPosition(tS);
    }

    private double[] keplerPosition(double tS) {
        double tk = wrapWeek(tS - toeS);
        double a = sqrtA * sqrtA;
        double mu = system == 'G' || system == 'J' ? MU_GPS : MU_GAL_BDS;
        double n = Math.sqrt(mu / (a * a * a)) + dn;
        double m = m0 + n * tk;
        double ecc = m;
        for (int k = 0; k < KEPLER_ITERATIONS; k++) ecc = m + e * Math.sin(ecc);
        double nu = Math.atan2(Math.sqrt(1 - e * e) * Math.sin(ecc), Math.cos(ecc) - e);
        double u0 = nu + w;
        double s2 = Math.sin(2 * u0);
        double c2 = Math.cos(2 * u0);
        double u = u0 + cus * s2 + cuc * c2;
        double r = a * (1 - e * Math.cos(ecc)) + crs * s2 + crc * c2;
        double inc = i0 + iDot * tk + cis * s2 + cic * c2;
        double x = r * Math.cos(u);
        double y = r * Math.sin(u);
        double[] pos;
        if (isBdsGeo) {
            double om = omega0 + omegaDot * tk - EARTH_RATE_RADPS * toeS;
            double gx = x * Math.cos(om) - y * Math.cos(inc) * Math.sin(om);
            double gy = x * Math.sin(om) + y * Math.cos(inc) * Math.cos(om);
            double gz = y * Math.sin(inc);
            double cf = Math.cos(BDS_GEO_TILT_RAD);
            double sf = Math.sin(BDS_GEO_TILT_RAD);
            double ry = cf * gy + sf * gz;
            double rz = -sf * gy + cf * gz;
            double z = EARTH_RATE_RADPS * tk;
            pos = new double[]{Math.cos(z) * gx + Math.sin(z) * ry, -Math.sin(z) * gx + Math.cos(z) * ry, rz};
        } else {
            double om = omega0 + (omegaDot - EARTH_RATE_RADPS) * tk - EARTH_RATE_RADPS * toeS;
            pos = new double[]{x * Math.cos(om) - y * Math.cos(inc) * Math.sin(om),
                    x * Math.sin(om) + y * Math.cos(inc) * Math.cos(om), y * Math.sin(inc)};
        }
        double tc = wrapWeek(tS - tocS);
        double dts = af0 + af1 * tc + af2 * tc * tc + REL_F * e * sqrtA * Math.sin(ecc);
        return new double[]{pos[0], pos[1], pos[2], dts};
    }

    private double[] glonassPosition(double tS) {
        double dt = wrapWeek(tS - toeS);
        double[] x = gloState.clone();
        double step = dt >= 0 ? GLO_STEP_S : -GLO_STEP_S;
        for (double left = dt; Math.abs(left) > 1e-9; ) {
            double h = Math.abs(left) > Math.abs(step) ? step : left;
            double[] k1 = gloDeriv(x);
            double[] k2 = gloDeriv(axpy(x, k1, h / 2));
            double[] k3 = gloDeriv(axpy(x, k2, h / 2));
            double[] k4 = gloDeriv(axpy(x, k3, h));
            for (int i = 0; i < 6; i++) x[i] += (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) * h / 6;
            left -= h;
        }
        return new double[]{x[0], x[1], x[2], -tauN + gammaN * dt};
    }

    private static double[] axpy(double[] x, double[] k, double h) {
        double[] out = new double[6];
        for (int i = 0; i < 6; i++) out[i] = x[i] + k[i] * h;
        return out;
    }

    private double[] gloDeriv(double[] x) {
        double r2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2];
        double r3 = r2 * Math.sqrt(r2);
        double a = 1.5 * J2_GLO * MU_GLO * RE_GLO_M * RE_GLO_M / r2 / r3;
        double b = 5.0 * x[2] * x[2] / r2;
        double c = -MU_GLO / r3 - a * (1 - b);
        double w2 = RATE_GLO_RADPS * RATE_GLO_RADPS;
        return new double[]{x[3], x[4], x[5],
                (c + w2) * x[0] + 2 * RATE_GLO_RADPS * x[4] + gloAcc[0],
                (c + w2) * x[1] - 2 * RATE_GLO_RADPS * x[3] + gloAcc[1],
                (c - 2 * a) * x[2] + gloAcc[2]};
    }

    /**
     * 수신 시각 tRx, 의사거리 prM, 수신기 위치 rx 에서 본 기하 거리.
     * 송신 시각의 위성 위치를 구하고 신호가 오는 동안의 지구 자전만큼 돌린다. 반환 {거리, x, y, z, dts}.
     */
    double[] geometricRange(double tRxS, double prM, double[] rx) {
        double[] p = position(tRxS - prM / C_MPS);
        p = position(tRxS - prM / C_MPS - p[3]);
        double[] sat = {p[0], p[1], p[2]};
        double[] rot = sat;
        for (int k = 0; k < 2; k++) {
            double tau = Geodesy.norm(Geodesy.sub(sat, rx)) / C_MPS;
            double ang = EARTH_RATE_RADPS * tau;
            rot = new double[]{sat[0] * Math.cos(ang) + sat[1] * Math.sin(ang),
                    -sat[0] * Math.sin(ang) + sat[1] * Math.cos(ang), sat[2]};
        }
        return new double[]{Geodesy.norm(Geodesy.sub(rot, rx)), rot[0], rot[1], rot[2], p[3]};
    }
}
