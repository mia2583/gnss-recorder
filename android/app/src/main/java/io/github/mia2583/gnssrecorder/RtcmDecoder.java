package io.github.mia2583.gnssrecorder;

import java.util.HashMap;
import java.util.Map;
import java.util.TreeMap;

/**
 * NTRIP 으로 받은 RTCM 3 바이트에서 기준국 좌표(1005)와 L1 의사거리(MSM5: 1075 GPS · 1085 GLONASS · 1095 Galileo ·
 * 1115 QZSS)를 꺼낸다. 형식: RTCM 10403.3 3.5.12 (MSM), 3.5.3 (1005).
 */
final class RtcmDecoder {
    private static final int PREAMBLE = 0xD3;
    private static final double MS_TO_M = Orbit.C_MPS / 1000;
    private static final int ROUGH_INVALID = 255;
    private static final long FINE_PR_INVALID = -16384;
    private static final double MOSCOW_OFFSET_S = 10800;
    private static final int LEAP_S = 18;

    /** 기준국 ECEF [m] (1005 가 없으면 null), GPS 주 초 → (위성 → 의사거리 m). */
    static final class Result {
        double[] baseEcef;
        final TreeMap<Double, Map<String, Double>> observations = new TreeMap<>();
    }

    private RtcmDecoder() {
    }

    static Result decode(byte[] d) {
        Result out = new Result();
        int i = 0;
        while (i < d.length - 6) {
            if ((d[i] & 0xFF) != PREAMBLE) {
                i++;
                continue;
            }
            int len = ((d[i + 1] & 0x03) << 8) | (d[i + 2] & 0xFF);
            if (i + 6 + len > d.length) break;
            // shortcut: CRC 를 확인하지 않는다, 깨진 메시지가 섞이는 회선이면 CRC24Q 검사를 넣을 것
            BitReader b = new BitReader(d, i + 3);
            i += 6 + len;
            int type = (int) b.u(12);
            if (type == 1005) {
                b.u(12 + 6 + 4);
                double x = b.s(38) * 1e-4;
                b.u(2);
                double y = b.s(38) * 1e-4;
                b.u(2);
                double z = b.s(38) * 1e-4;
                out.baseEcef = new double[]{x, y, z};
            } else {
                char sys = type == 1075 ? 'G' : type == 1085 ? 'R' : type == 1095 ? 'E' : type == 1115 ? 'J' : 0;
                if (sys != 0) decodeMsm5(b, sys, out);
            }
        }
        return out;
    }

    /** L1 신호 번호: 1C, Galileo 는 1X 도 받는다. */
    private static boolean isL1(char sys, int sig) {
        return sig == 2 || (sys == 'E' && sig == 5);
    }

    private static void decodeMsm5(BitReader b, char sys, Result out) {
        b.u(12);
        long epoch = b.u(30);
        b.u(1 + 3 + 7 + 2 + 2 + 1 + 3);
        double tow;
        if (sys == 'R') {
            // GLONASS: 요일 3비트 + 모스크바 시각(UTC+3h) 하루 중 ms → GPS 주 초
            double s = (epoch >> 27) * 86400.0 + (epoch & ((1L << 27) - 1)) / 1000.0 - MOSCOW_OFFSET_S + LEAP_S;
            tow = (s % Orbit.WEEK_S + Orbit.WEEK_S) % Orbit.WEEK_S;
        } else {
            tow = epoch / 1000.0;
        }
        long satMask = b.u(64);
        long sigMask = b.u(32);
        int[] sats = setBits(satMask, 64);
        int[] sigs = setBits(sigMask, 32);
        int cells = sats.length * sigs.length;
        boolean[] cellOn = new boolean[cells];
        for (int k = 0; k < cells; k++) cellOn[k] = b.u(1) == 1;
        long[] roughInt = new long[sats.length];
        long[] roughMod = new long[sats.length];
        for (int k = 0; k < sats.length; k++) roughInt[k] = b.u(8);
        for (int k = 0; k < sats.length; k++) b.u(4);
        for (int k = 0; k < sats.length; k++) roughMod[k] = b.u(10);
        for (int k = 0; k < sats.length; k++) b.s(14);
        Map<String, Double> row = out.observations.computeIfAbsent(Math.round(tow * 1000) / 1000.0, t -> new HashMap<>());
        for (int k = 0; k < cells; k++) {
            if (!cellOn[k]) continue;
            long fine = b.s(15);
            int s = k / sigs.length;
            int sig = sigs[k % sigs.length];
            if (isL1(sys, sig) && roughInt[s] != ROUGH_INVALID && fine != FINE_PR_INVALID) {
                double ms = roughInt[s] + roughMod[s] / 1024.0 + fine * Math.pow(2, -24);
                row.put(String.format("%c%02d", sys, sats[s]), ms * MS_TO_M);
            }
        }
    }

    private static int[] setBits(long mask, int n) {
        int count = Long.bitCount(mask);
        int[] out = new int[count];
        int j = 0;
        for (int k = 0; k < n; k++) if (((mask >> (n - 1 - k)) & 1) != 0) out[j++] = k + 1;
        return out;
    }

    /** RTCM 메시지 본문을 MSB 우선으로 읽는다. */
    static final class BitReader {
        private final byte[] d;
        private long pos;

        BitReader(byte[] d, int startByte) {
            this.d = d;
            this.pos = startByte * 8L;
        }

        long u(int n) {
            long v = 0;
            for (int k = 0; k < n; k++, pos++) {
                int byteIdx = (int) (pos >> 3);
                int bit = byteIdx < d.length ? (d[byteIdx] >> (7 - (pos & 7))) & 1 : 0;
                v = (v << 1) | bit;
            }
            return v;
        }

        long s(int n) {
            long v = u(n);
            return (v >> (n - 1)) != 0 ? v - (1L << n) : v;
        }
    }
}
