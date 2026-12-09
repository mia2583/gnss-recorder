// nmea.js 검증 (node --test)
// 정상: RMC+GST → 행, 남반구·서경 부호, 노트→m/s
// 경계: GST 없음 → accuracy 빈 칸, 속도·방향 빈 값 유지, 정지 직후 flush
// 거부: 체크섬 불일치, RMC 무효(V)
import assert from 'node:assert/strict';
import test from 'node:test';

import { checksumOk, EpochAssembler, formatT, ggaStatus, phoneRow, splitSentence } from './nmea.js';

function nmea(body) {
  let cs = 0;
  for (const ch of body) cs ^= ch.charCodeAt(0);
  return `$${body}*${cs.toString(16).toUpperCase().padStart(2, '0')}`;
}

test('실제 F9P 출력의 체크섬을 통과시키고 깨진 줄은 거른다', () => {
  assert.ok(checksumOk('$GNGGA,,,,,,0,00,99.99,,,,,,*56'));
  assert.ok(checksumOk('$GNRMC,,V,,,,,,,,,,N,V*37'));
  assert.ok(!checksumOk('$GNRMC,,V,,,,,,,,,,N,V*38'));
  assert.ok(!checksumOk('$GNRMC,,V,,,'));
});

test('같은 시각의 RMC·GST를 한 행으로 묶는다', () => {
  const a = new EpochAssembler();
  // 2026-12-08 09:34:10.20 UTC, 37°29.04420'N 127°07.00000'E, 1 knot, 45.5°
  assert.equal(a.push(splitSentence(nmea('GNRMC,093410.20,A,3729.04420,N,12707.00000,E,1.000,45.5,081226,,,R,V'))), null);
  assert.equal(a.push(splitSentence(nmea('GNGST,093410.20,0.5,0.1,0.1,0,0.030,0.040,0.05'))), null);
  const row = a.push(splitSentence(nmea('GNRMC,093410.30,V,,,,,,,081226,,,N,V')));
  assert.equal(row, '1796722450.200,37.484070000,127.116666667,0.050,0.514,45.5');
  assert.equal(a.flush(), null); // 무효(V) 위치는 행을 만들지 않음
});

test('GST가 없거나 속도·방향이 비면 빈 칸, 남반구·서경은 음수', () => {
  const a = new EpochAssembler();
  a.push(splitSentence(nmea('GNRMC,000000.00,A,3352.00000,S,15112.00000,W,,,010127,,,A,V')));
  assert.equal(a.flush(), '1798761600.000,-33.866666667,-151.200000000,,,');
});

test('GGA 상태와 epoch 초 표기', () => {
  assert.deepEqual(ggaStatus(splitSentence(nmea('GNGGA,093410.20,3729.0,N,12707.0,E,4,12,0.6,50,M,20,M,1.0,0001'))),
    { quality: 'RTK 고정', sats: '12', age: '1.0', station: '0001' });
  assert.equal(formatT(1796722450005), '1796722450.005');
});

test('휴대폰 위치: speed·heading null/NaN은 빈 칸', () => {
  const pos = { timestamp: 1796722450208.4, coords: { latitude: 37.5, longitude: 127.1, accuracy: 3.3, speed: null, heading: NaN } };
  assert.equal(phoneRow(pos), '1796722450.208,37.5,127.1,3.3,,');
});
