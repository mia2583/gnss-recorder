package io.github.mia2583.gnssrecorder;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Nmea 검증 — 웹 페이지 nmea.test.mjs와 같은 기대값을 쓴다.
 * 정상: RMC+GST → 행, 남반구·서경 부호, 노트→m/s
 * 경계: GST 없음 → accuracy 빈 칸, 속도·방향 빈 값 유지, 정지 직후 flush
 * 거부: 체크섬 불일치, RMC 무효(V)
 */
public class NmeaTest {
    private static String nmea(String body) {
        int cs = 0;
        for (char ch : body.toCharArray()) cs ^= ch;
        return String.format("$%s*%02X", body, cs);
    }

    @Test
    public void 실제_F9P_출력의_체크섬을_통과시키고_깨진_줄은_거른다() {
        assertTrue(Nmea.checksumOk("$GNGGA,,,,,,0,00,99.99,,,,,,*56"));
        assertTrue(Nmea.checksumOk("$GNRMC,,V,,,,,,,,,,N,V*37"));
        assertFalse(Nmea.checksumOk("$GNRMC,,V,,,,,,,,,,N,V*38"));
        assertFalse(Nmea.checksumOk("$GNRMC,,V,,,"));
        assertFalse(Nmea.checksumOk(""));
    }

    @Test
    public void 같은_시각의_RMC와_GST를_한_행으로_묶는다() {
        Nmea.EpochAssembler a = new Nmea.EpochAssembler();
        // 2026-12-08 09:34:10.20 UTC, 37°29.04420'N 127°07.00000'E, 1 knot, 45.5°
        assertNull(a.push(Nmea.split(nmea("GNRMC,093410.20,A,3729.04420,N,12707.00000,E,1.000,45.5,081226,,,R,V"))));
        assertNull(a.push(Nmea.split(nmea("GNGST,093410.20,0.5,0.1,0.1,0,0.030,0.040,0.05"))));
        String row = a.push(Nmea.split(nmea("GNRMC,093410.30,V,,,,,,,081226,,,N,V")));
        assertEquals("1796722450.200,37.484070000,127.116666667,0.050,0.514,45.5", row);
        assertNull(a.flush()); // 무효(V) 위치는 행을 만들지 않음
    }

    @Test
    public void GST가_없거나_속도_방향이_비면_빈_칸_남반구_서경은_음수() {
        Nmea.EpochAssembler a = new Nmea.EpochAssembler();
        a.push(Nmea.split(nmea("GNRMC,000000.00,A,3352.00000,S,15112.00000,W,,,010127,,,A,V")));
        assertEquals("1798761600.000,-33.866666667,-151.200000000,,,", a.flush());
    }

    @Test
    public void GGA_상태와_epoch_초_표기() {
        assertEquals("상태: RTK 고정 · 위성 12개 · 보정 나이 1.0초",
                Nmea.ggaText(Nmea.split(nmea("GNGGA,093410.20,3729.0,N,12707.0,E,4,12,0.6,50,M,20,M,1.0,0001"))));
        assertEquals("1796722450.005", Nmea.formatT(1796722450005L));
    }

    @Test
    public void 휴대폰_위치로_만든_GGA는_체크섬이_맞고_도분_변환이_정확하다() {
        // 2026-12-08 09:34:10 UTC, 37.48407°N 127.1166667°E → 3729.04420 N, 12707.00000 E
        String g = Nmea.gga(1796722450200L, 37.48407, 127.11666667, 50.04);
        assertEquals("$GPGGA,093410.00,3729.04420,N,12707.00000,E,1,10,1.0,50.0,M,0.0,M,,*", g.substring(0, g.length() - 2));
        assertTrue(Nmea.checksumOk(g));
        // 경계: 59.9999999분은 60.00000분이 아니라 다음 도로 올림, 남반구·서경
        assertTrue(Nmea.gga(0, -33.99999999, -0.5, 0).contains(",3400.00000,S,00030.00000,W,"));
    }

    @Test
    public void 휴대폰_위치_없는_속도_방향은_빈_칸_지수_표기_없음() {
        assertEquals("1796722450.208,37.5,127.1,3.3,,", Nmea.phoneRow(1796722450208L, 37.5, 127.1, 3.3f, null, null));
        assertEquals("1796722450.208,37.5,127.1,3.3,0.00010,90.0", Nmea.phoneRow(1796722450208L, 37.5, 127.1, 3.3f, 1e-4f, 90f));
    }
}
