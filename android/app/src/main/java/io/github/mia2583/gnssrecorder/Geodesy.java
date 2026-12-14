package io.github.mia2583.gnssrecorder;

/** WGS84 ECEF [m] ↔ 위도 · 경도 [deg] · 높이 [m], 그리고 그 지점의 동 · 북 · 위(ENU) 회전. */
final class Geodesy {
    private static final double A_M = 6378137.0;
    private static final double F = 1 / 298.257223563;
    private static final double E2 = F * (2 - F);

    private Geodesy() {
    }

    /** ECEF → {위도 deg, 경도 deg, 높이 m}. */
    static double[] toLlh(double[] p) {
        double lon = Math.atan2(p[1], p[0]);
        double r = Math.hypot(p[0], p[1]);
        double lat = Math.atan2(p[2], r * (1 - E2));
        double h = 0;
        for (int i = 0; i < 6; i++) {
            double n = A_M / Math.sqrt(1 - E2 * Math.sin(lat) * Math.sin(lat));
            h = r / Math.cos(lat) - n;
            lat = Math.atan2(p[2], r * (1 - E2 * n / (n + h)));
        }
        return new double[]{Math.toDegrees(lat), Math.toDegrees(lon), h};
    }

    static double[] toEcef(double latDeg, double lonDeg, double hM) {
        double la = Math.toRadians(latDeg);
        double lo = Math.toRadians(lonDeg);
        double n = A_M / Math.sqrt(1 - E2 * Math.sin(la) * Math.sin(la));
        return new double[]{(n + hM) * Math.cos(la) * Math.cos(lo), (n + hM) * Math.cos(la) * Math.sin(lo),
                (n * (1 - E2) + hM) * Math.sin(la)};
    }

    /** ECEF 벡터를 p 지점의 동 · 북 · 위 성분으로 바꾸는 3×3 회전 (행 = 동, 북, 위). */
    static double[][] enuRotation(double[] p) {
        double[] llh = toLlh(p);
        double la = Math.toRadians(llh[0]);
        double lo = Math.toRadians(llh[1]);
        return new double[][]{
                {-Math.sin(lo), Math.cos(lo), 0},
                {-Math.sin(la) * Math.cos(lo), -Math.sin(la) * Math.sin(lo), Math.cos(la)},
                {Math.cos(la) * Math.cos(lo), Math.cos(la) * Math.sin(lo), Math.sin(la)}};
    }

    static double[] rotate(double[][] r, double[] v) {
        return new double[]{dot(r[0], v), dot(r[1], v), dot(r[2], v)};
    }

    static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    static double[] sub(double[] a, double[] b) {
        return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    static double norm(double[] a) {
        return Math.sqrt(dot(a, a));
    }
}
