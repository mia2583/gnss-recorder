package io.github.mia2583.gnssrecorder;

import java.math.BigDecimal;
import java.time.LocalDateTime;
import java.time.ZoneOffset;
import java.util.Locale;

/** NMEA(RMC·GST·GGA) → CSV 행 변환. 웹 페이지의 nmea.js와 같은 규칙을 따른다. */
final class Nmea {
    static final String CSV_HEADER = "t,lat,lon,accuracy,speed,heading\n";
    private static final double KNOT_TO_MS = 0.514444;

    private Nmea() {
    }

    /** NMEA 체크섬이 맞으면 true. 잘린 줄 · 깨진 줄을 거른다. */
    static boolean checksumOk(String line) {
        int star = line.lastIndexOf('*');
        if (line.isEmpty() || line.charAt(0) != '$' || star < 0 || star + 3 > line.length()) return false;
        int cs = 0;
        for (int i = 1; i < star; i++) cs ^= line.charAt(i);
        try {
            return cs == Integer.parseInt(line.substring(star + 1, star + 3), 16);
        } catch (NumberFormatException e) {
            return false;
        }
    }

    /** 체크섬이 맞는 문장을 [종류(RMC 등), ...필드]로 나눈다. 아니면 null. */
    static String[] split(String line) {
        if (!checksumOk(line)) return null;
        String[] f = line.substring(1, line.lastIndexOf('*')).split(",", -1);
        if (f[0].length() < 3) return null;
        f[0] = f[0].substring(2); // 송신기 구분(GN, GP …) 제거
        return f;
    }

    /** epoch 밀리초 → 소수점 3자리 epoch 초 문자열 (정수 연산으로 float 오차 방지). */
    static String formatT(long ms) {
        return (ms / 1000) + "." + String.format(Locale.US, "%03d", ms % 1000);
    }

    /** NMEA 도·분(ddmm.mmmm) → 십진수 도. */
    private static double toDegrees(String value, String hemi) {
        int dot = value.indexOf('.');
        if (dot < 0) dot = value.length();
        double deg = Double.parseDouble(value.substring(0, dot - 2)) + Double.parseDouble(value.substring(dot - 2)) / 60;
        return hemi.equals("S") || hemi.equals("W") ? -deg : deg;
    }

    /** RMC 시각(hhmmss.ss) + 날짜(ddmmyy) → epoch 밀리초 (UTC). */
    private static long rmcEpochMs(String time, String date) {
        LocalDateTime t = LocalDateTime.of(2000 + Integer.parseInt(date.substring(4, 6)), Integer.parseInt(date.substring(2, 4)),
                Integer.parseInt(date.substring(0, 2)), Integer.parseInt(time.substring(0, 2)), Integer.parseInt(time.substring(2, 4)));
        return t.toEpochSecond(ZoneOffset.UTC) * 1000 + Math.round(Double.parseDouble(time.substring(4)) * 1000);
    }

    /** RMC 필드 → CSV 행. 위치가 무효(V)이거나 날짜가 없으면 null. */
    private static String rmcRow(String[] f, String accuracy) {
        if (f.length < 10 || !f[2].equals("A") || f[3].isEmpty() || f[9].isEmpty()) return null;
        String speed = f[7].isEmpty() ? "" : String.format(Locale.US, "%.3f", Double.parseDouble(f[7]) * KNOT_TO_MS);
        return String.join(",", formatT(rmcEpochMs(f[1], f[9])),
                String.format(Locale.US, "%.9f", toDegrees(f[3], f[4])),
                String.format(Locale.US, "%.9f", toDegrees(f[5], f[6])), accuracy, speed, f[8]);
    }

    /** GST 위도·경도 표준편차 → 수평 정확도(DRMS, m). 값이 없으면 빈 칸. */
    private static String gstAccuracy(String[] f) {
        if (f.length < 8 || f[6].isEmpty() || f[7].isEmpty()) return "";
        return String.format(Locale.US, "%.3f", Math.hypot(Double.parseDouble(f[6]), Double.parseDouble(f[7])));
    }

    /**
     * 같은 시각의 RMC·GST를 모아 한 행으로 만든다.
     * push()는 앞 시각의 묶음이 끝났을 때 그 행을 돌려준다(없으면 null). 기록을 멈출 때 flush()를 부른다.
     */
    static final class EpochAssembler {
        private String time;
        private String[] rmc;
        private String acc = "";

        String push(String[] f) {
            if ((!f[0].equals("RMC") && !f[0].equals("GST")) || f.length < 2 || f[1].isEmpty()) return null;
            String done = time != null && !time.equals(f[1]) ? flush() : null;
            if (time == null) time = f[1];
            if (f[0].equals("RMC")) rmc = f;
            else acc = gstAccuracy(f);
            return done;
        }

        String flush() {
            String row = rmc != null ? rmcRow(rmc, acc) : null;
            time = null;
            rmc = null;
            acc = "";
            return row;
        }
    }

    /** GGA 위치 품질 숫자 → 한국어 이름. */
    static String quality(String q) {
        switch (q) {
            case "0": return "위치 없음";
            case "1": return "일반";
            case "2": return "DGNSS";
            case "4": return "RTK 고정";
            case "5": return "RTK 부동";
            case "6": return "추측항법";
            default: return q;
        }
    }

    /** GGA 필드 → 화면 표시용 상태 한 줄. */
    static String ggaText(String[] f) {
        if (f.length < 15) return "GGA 형식 오류";
        return "상태: " + quality(f[6]) + " · 위성 " + (f[7].isEmpty() ? "0" : f[7]) + "개 · 보정 나이 "
                + (f[13].isEmpty() ? "-" : f[13]) + "초";
    }

    /** 휴대폰 위치 → CSV 행. 없는 값(null)은 빈 칸. */
    static String phoneRow(long timeMs, double lat, double lon, Float accuracy, Float speed, Float bearing) {
        return String.join(",", formatT(timeMs), plain(lat), plain(lon), plain(accuracy), plain(speed), plain(bearing));
    }

    /** 휴대폰 위치 → 캐스터에 보낼 GGA. VRS는 대략적인 위치만 쓰므로 품질 1 · 위성 10 · HDOP 1.0으로 채운다. */
    static String gga(long timeMs, double lat, double lon, double alt) {
        long s = Math.floorMod(timeMs / 1000, 86400L);
        String body = String.format(Locale.US, "GPGGA,%02d%02d%02d.00,%s,%s,%s,%s,1,10,1.0,%.1f,M,0.0,M,,",
                s / 3600, s / 60 % 60, s % 60, degMin(Math.abs(lat), 2), lat < 0 ? "S" : "N",
                degMin(Math.abs(lon), 3), lon < 0 ? "W" : "E", alt);
        int cs = 0;
        for (char ch : body.toCharArray()) cs ^= ch;
        return String.format("$%s*%02X", body, cs);
    }

    /** 십진수 도 → NMEA 도·분(ddmm.mmmmm). 1e-5분 정수로 반올림해 59.999995분이 60.00000분이 되지 않게 한다. */
    private static String degMin(double deg, int width) {
        long u = Math.round(deg * 60 * 100_000);
        return String.format(Locale.US, "%0" + width + "d%02d.%05d", u / 6_000_000, u / 100_000 % 60, u % 100_000);
    }

    /** 지수 표기(1.0E-4) 없이 숫자를 쓴다. float은 float 그대로의 짧은 표기(3.3)를 쓴다. */
    private static String plain(Number v) {
        return v == null ? "" : new BigDecimal(v.toString()).toPlainString();
    }
}
