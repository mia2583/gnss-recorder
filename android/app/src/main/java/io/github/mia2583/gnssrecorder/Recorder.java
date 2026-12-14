package io.github.mia2583.gnssrecorder;

import android.Manifest;
import android.content.ContentResolver;
import android.content.ContentValues;
import android.content.Context;
import android.content.Intent;
import android.content.pm.PackageManager;
import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;
import android.location.GnssClock;
import android.location.GnssMeasurement;
import android.location.GnssMeasurementRequest;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Environment;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.provider.MediaStore;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.BufferedReader;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Base64;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/** F9P(USB) · NTRIP · 휴대폰 위치 · 파일 기록을 모두 맡는다. 화면과 서비스가 함께 쓰는 하나뿐인 객체. */
final class Recorder {
    static final Recorder I = new Recorder();

    static final String SAVE_DIR = Environment.DIRECTORY_DOWNLOADS + "/gnss-recorder";
    private static final int NTRIP_RETRY_MS = 5_000;
    private static final int NTRIP_IDLE_LIMIT_MS = 60_000;
    private static final int GGA_INTERVAL_MS = 10_000;

    // ---------- 화면 표시용 상태 ----------
    volatile String usbStatus = "연결 안 됨";
    volatile boolean usbError;
    volatile String ntripStatus = "연결 안 됨";
    volatile boolean ntripError;
    volatile boolean forwardToF9p = true;

    // ---------- F9P ----------
    private volatile UsbDeviceConnection usb;
    private volatile UsbEndpoint epOut;
    private volatile Thread usbThread;
    private long nmeaLines;
    private volatile String lastGga;
    private volatile String ggaText;

    // ---------- NTRIP ----------
    private volatile Thread ntripThread;
    private volatile Socket ntripSocket;
    private long rtcmTotal;
    private volatile String phoneGga; // F9P 위치가 없을 때 캐스터에 대신 보낼 휴대폰 위치

    // ---------- 녹화 ----------
    private Session rec;
    private String lastResult;
    /** 녹화를 시작할 때마다 늘린다. 이전 녹화의 위치 계산 결과가 새 녹화 상태를 덮지 않게 한다. */
    private int sessionNumber;
    private LocationListener locationListener;
    private GnssMeasurementsEvent.Callback rawCallback;
    private GnssNavigationMessage.Callback navCallback;
    /** 궤도 메시지 type 상위 바이트 → 위성 시스템 이름 (GnssNavigationMessage.TYPE_*). */
    private static final String[] NAV_SYSTEMS = {"?", "GPS", "SBAS", "GLONASS", "QZSS", "BeiDou", "Galileo", "IRNSS"};

    /** GnssLogger(Google)의 Raw 열 순서. 같은 형식이라 RINEX 변환 도구를 그대로 쓸 수 있다. */
    private static final String RAW_HEADER = "# Raw,utcTimeMillis,TimeNanos,LeapSecond,TimeUncertaintyNanos,FullBiasNanos,"
            + "BiasNanos,BiasUncertaintyNanos,DriftNanosPerSecond,DriftUncertaintyNanosPerSecond,"
            + "HardwareClockDiscontinuityCount,Svid,TimeOffsetNanos,State,ReceivedSvTimeNanos,"
            + "ReceivedSvTimeUncertaintyNanos,Cn0DbHz,PseudorangeRateMetersPerSecond,"
            + "PseudorangeRateUncertaintyMetersPerSecond,AccumulatedDeltaRangeState,AccumulatedDeltaRangeMeters,"
            + "AccumulatedDeltaRangeUncertaintyMeters,CarrierFrequencyHz,CarrierCycles,CarrierPhase,"
            + "CarrierPhaseUncertainty,MultipathIndicator,SnrInDb,ConstellationType,AgcDb,BasebandCn0DbHz,"
            + "FullInterSignalBiasNanos,FullInterSignalBiasUncertaintyNanos,SatelliteInterSignalBiasNanos,"
            + "SatelliteInterSignalBiasUncertaintyNanos,CodeType,ChipsetElapsedRealtimeNanos\n";

    private Recorder() {
    }

    /** 녹화 한 번의 파일과 집계. */
    private static final class Session {
        final boolean rtk;
        final boolean usePhone;
        final long startMs = SystemClock.elapsedRealtime();
        final Nmea.EpochAssembler assembler = new Nmea.EpochAssembler();
        final OutputStream f9p;
        final OutputStream phone;
        final OutputStream raw;
        final OutputStream rtcm;
        final OutputStream nmea;
        // 종료 후 위치 계산에서 다시 읽을 파일
        final Uri rawUri;
        final Uri navUri;
        final Uri rtcmUri;
        long f9pRows;
        long phoneRows;
        long rtcmBytes;
        String lastF9p;
        String lastPhone;
        String note;
        // 원시 측정값: 마지막 묶음의 위성 수 · ADR 유효 수, 누적 ADR 유효 건수
        long rawEpochs;
        long adrTotal;
        long lastRawMs;
        int rawSats;
        int rawAdr;
        Boolean fullTracking;
        String rawNote;
        // 궤도 메시지(위성이 방송하는 원본 비트): 시스템별 건수
        final OutputStream nav;
        final long[] navCount = new long[NAV_SYSTEMS.length];
        long lastNavMs;
        String navNote;

        Session(ContentResolver r, boolean rtk, boolean usePhone) throws IOException {
            this.rtk = rtk;
            this.usePhone = usePhone;
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            f9p = open(r, "f9p_" + (rtk ? "rtk" : "nortk") + "_" + stamp + ".csv", "text/csv");
            phone = usePhone ? open(r, "phone_" + stamp + ".csv", "text/csv") : null;
            rawUri = usePhone ? create(r, "raw_" + stamp + ".txt", "text/plain") : null;
            raw = usePhone ? open(r, rawUri) : null;
            navUri = usePhone ? create(r, "nav_" + stamp + ".txt", "text/plain") : null;
            nav = usePhone ? open(r, navUri) : null;
            rtcmUri = create(r, "rtcm_" + stamp + ".rtcm", "application/octet-stream");
            rtcm = open(r, rtcmUri);
            nmea = open(r, "nmea_" + stamp + ".nmea", "application/octet-stream");
            f9p.write(Nmea.CSV_HEADER.getBytes(StandardCharsets.US_ASCII));
            if (phone != null) phone.write(Nmea.CSV_HEADER.getBytes(StandardCharsets.US_ASCII));
            if (raw != null) {
                raw.write(("# gnss-recorder raw GNSS measurements. Manufacturer: " + Build.MANUFACTURER + " Model: "
                        + Build.MODEL + " Android: " + Build.VERSION.RELEASE + "\n" + RAW_HEADER)
                        .getBytes(StandardCharsets.US_ASCII));
            }
            if (nav != null) {
                // GnssLogger Nav 형식. Data는 메시지 원본 바이트를 부호 있는 십진수로 나열한다
                nav.write("# Nav,utcTimeMillis,Svid,Type,Status,MessageId,Sub-messageId,Data(Bytes)\n"
                        .getBytes(StandardCharsets.US_ASCII));
            }
        }

        /** 다운로드/gnss-recorder 폴더에 새 파일을 만든다. 녹화 중에도 계속 써서 앱이 죽어도 앞부분은 남는다. */
        private static OutputStream open(ContentResolver r, String name, String mime) throws IOException {
            return open(r, create(r, name, mime));
        }

        private static Uri create(ContentResolver r, String name, String mime) throws IOException {
            ContentValues v = new ContentValues();
            v.put(MediaStore.MediaColumns.DISPLAY_NAME, name);
            v.put(MediaStore.MediaColumns.MIME_TYPE, mime);
            v.put(MediaStore.MediaColumns.RELATIVE_PATH, SAVE_DIR);
            Uri uri = r.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, v);
            if (uri == null) throw new IOException(name + " 파일을 만들 수 없습니다");
            return uri;
        }

        private static OutputStream open(ContentResolver r, Uri uri) throws IOException {
            OutputStream os = r.openOutputStream(uri);
            if (os == null) throw new IOException(uri + " 파일을 열 수 없습니다");
            return new BufferedOutputStream(os);
        }

        void flushAll() throws IOException {
            for (OutputStream os : new OutputStream[]{f9p, phone, raw, nav, rtcm, nmea}) if (os != null) os.flush();
        }

        void closeAll() {
            for (OutputStream os : new OutputStream[]{f9p, phone, raw, nav, rtcm, nmea}) {
                try {
                    if (os != null) os.close();
                } catch (IOException ignored) {
                    // 닫기 실패는 이미 쓴 내용에 영향이 없다
                }
            }
        }
    }

    // =====================================================================
    // F9P (USB)
    // =====================================================================

    /** 권한을 받은 F9P를 연다. 실패하면 이유를, 성공하면 null을 돌려준다. */
    synchronized String connectUsb(UsbManager um, UsbDevice dev) {
        closeUsb(null);
        UsbDeviceConnection c = um.openDevice(dev);
        if (c == null) return "장치를 열 수 없습니다";

        UsbInterface data = null;
        UsbEndpoint in = null;
        UsbEndpoint out = null;
        for (int i = 0; i < dev.getInterfaceCount() && data == null; i++) {
            UsbInterface itf = dev.getInterface(i);
            UsbEndpoint bulkIn = null;
            UsbEndpoint bulkOut = null;
            for (int e = 0; e < itf.getEndpointCount(); e++) {
                UsbEndpoint ep = itf.getEndpoint(e);
                if (ep.getType() != UsbConstants.USB_ENDPOINT_XFER_BULK) continue;
                if (ep.getDirection() == UsbConstants.USB_DIR_IN) bulkIn = ep;
                else bulkOut = ep;
            }
            if (bulkIn != null) {
                data = itf;
                in = bulkIn;
                out = bulkOut;
            }
        }
        if (data == null) {
            c.close();
            return "bulk IN 통로를 찾지 못했습니다";
        }
        // 안드로이드 기본 드라이버(cdc_acm)가 잡고 있어도 앱은 force=true로 떼어낼 수 있다
        for (int i = 0; i < dev.getInterfaceCount(); i++) c.claimInterface(dev.getInterface(i), true);
        if (!c.claimInterface(data, true)) {
            c.close();
            return "데이터 인터페이스를 잡지 못했습니다";
        }

        usb = c;
        epOut = out;
        nmeaLines = 0;
        setUsb("연결됨 · 데이터 대기 중", false);
        final UsbEndpoint epIn = in;
        Thread t = new Thread(() -> readUsb(c, epIn), "usb");
        usbThread = t;
        t.start();
        return null;
    }

    /** F9P 연결을 닫는다. reason이 있으면 오류로 표시한다. */
    synchronized void closeUsb(String reason) {
        usbThread = null;
        UsbDeviceConnection c = usb;
        usb = null;
        epOut = null;
        if (c != null) c.close();
        if (reason != null) setUsb(reason, true);
    }

    boolean usbConnected() {
        return usb != null;
    }

    private void setUsb(String text, boolean error) {
        usbStatus = text;
        usbError = error;
    }

    private void readUsb(UsbDeviceConnection c, UsbEndpoint in) {
        byte[] buf = new byte[16384];
        StringBuilder pending = new StringBuilder();
        Thread me = Thread.currentThread();
        while (usbThread == me) {
            long start = System.nanoTime();
            int n = c.bulkTransfer(in, buf, buf.length, 500);
            if (n <= 0) {
                // 시간 초과가 아닌 즉시 실패는 장치가 빠진 것이므로 헛돌지 않게 잠시 쉰다
                if (System.nanoTime() - start < 10_000_000L) sleepQuietly(100);
                continue;
            }
            for (int i = 0; i < n; i++) {
                char ch = (char) (buf[i] & 0xff);
                if (ch == '\n') {
                    onNmeaLine(pending.toString().trim());
                    pending.setLength(0);
                } else if (pending.length() < 4096) { // 줄바꿈 없는 쓰레기가 무한히 쌓이지 않게
                    pending.append(ch);
                }
            }
        }
    }

    private void onNmeaLine(String line) {
        String[] f = Nmea.split(line);
        if (f == null) return;
        nmeaLines++;
        try {
            if (f[0].equals("GGA")) {
                lastGga = line;
                ggaText = Nmea.ggaText(f);
            }
            synchronized (this) {
                if (rec != null) {
                    write(rec.nmea, line + "\n");
                    String row = rec.assembler.push(f);
                    if (row != null) addF9pRow(row);
                }
            }
        } catch (RuntimeException e) {
            // 체크섬은 맞지만 형식이 이상한 문장 하나 때문에 수신이 멈추지 않게 한다
        }
        setUsb("연결됨 · 수신 문장 " + nmeaLines + "\n" + (ggaText != null ? ggaText : "GGA 대기 중"), false);
    }

    private void sendToF9p(byte[] b, int n) {
        UsbDeviceConnection c = usb;
        UsbEndpoint out = epOut;
        if (c == null || out == null) return;
        for (int off = 0; off < n; off += 16384) {
            if (c.bulkTransfer(out, b, off, Math.min(16384, n - off), 1000) < 0) {
                setUsb("보정 데이터를 F9P에 전달하지 못했습니다", true);
                return;
            }
        }
    }

    // =====================================================================
    // NTRIP
    // =====================================================================

    /** 캐스터에 접속해 보정 데이터를 받는다. 끊기면 5초 뒤 다시 접속한다. */
    void startNtrip(Context ctx, String host, int port, String mount, String user, String pass) {
        stopNtrip();
        // VRS는 대략적인 위치만 있으면 되므로 녹화 전이라도 휴대폰의 마지막 위치를 GGA로 쓸 수 있게 해 둔다
        if (ctx.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED) {
            LocationManager lm = ctx.getSystemService(LocationManager.class);
            for (String p : new String[]{LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER}) {
                Location l = lm.getLastKnownLocation(p);
                if (l != null) {
                    setPhoneGga(l);
                    break;
                }
            }
        }
        Thread t = new Thread(() -> ntripLoop(host, port, mount, user, pass), "ntrip");
        ntripThread = t;
        t.start();
    }

    void stopNtrip() {
        Thread t = ntripThread;
        ntripThread = null;
        closeQuietly(ntripSocket);
        if (t != null) {
            t.interrupt();
            setNtrip("연결 끊음", false);
        }
    }

    boolean ntripRunning() {
        return ntripThread != null;
    }

    private void setNtrip(String text, boolean error) {
        ntripStatus = text;
        ntripError = error;
    }

    private void ntripLoop(String host, int port, String mount, String user, String pass) {
        Thread me = Thread.currentThread();
        while (ntripThread == me) {
            setNtrip("연결 중…", false);
            String why;
            try {
                why = streamNtrip(me, host, port, mount, user, pass);
            } catch (IOException e) {
                why = "연결 실패: " + e.getMessage();
            }
            if (ntripThread != me) return;
            setNtrip(why + "\n" + NTRIP_RETRY_MS / 1000 + "초 뒤 다시 연결합니다", true);
            if (!sleepQuietly(NTRIP_RETRY_MS)) return;
        }
    }

    /** 한 번 접속해 끊길 때까지 받는다. 끊긴 이유를 돌려준다. */
    private String streamNtrip(Thread me, String host, int port, String mount, String user, String pass) throws IOException {
        try (Socket s = new Socket()) {
            ntripSocket = s;
            s.connect(new InetSocketAddress(host, port), 10_000);
            s.setSoTimeout(5_000);
            OutputStream out = s.getOutputStream();
            InputStream in = new BufferedInputStream(s.getInputStream());

            // NTRIP 1.0 요청: 응답이 청크 인코딩 없이 바로 RTCM으로 와서 처리가 단순하다
            String auth = Base64.getEncoder().encodeToString((user + ":" + pass).getBytes(StandardCharsets.UTF_8));
            out.write(("GET /" + mount + " HTTP/1.0\r\nHost: " + host + "\r\nUser-Agent: NTRIP gnss-recorder\r\n"
                    + "Accept: */*\r\nAuthorization: Basic " + auth + "\r\nConnection: close\r\n\r\n")
                    .getBytes(StandardCharsets.ISO_8859_1));
            sendGga(out); // VRS 마운트는 내 위치(GGA)를 받아야 보정을 보낸다

            String first = readLine(in);
            if (first.startsWith("HTTP/")) {
                if (!first.contains(" 200")) return explain(first);
                while (!readLine(in).isEmpty()) {
                    // 응답 헤더는 쓰지 않는다
                }
            } else if (first.startsWith("ICY 200")) {
                in.mark(2);
                if (in.read() != '\r' || in.read() != '\n') in.reset(); // 일부 캐스터가 붙이는 빈 줄
            } else {
                return explain(first);
            }
            setNtrip("접속됨 · 보정 데이터 대기 중" + (ggaSource() == null ? " (보낼 위치가 아직 없음)" : ""), false);

            byte[] buf = new byte[4096];
            long lastData = System.currentTimeMillis();
            long lastGgaSent = lastData;
            while (ntripThread == me) {
                int n;
                try {
                    n = in.read(buf);
                } catch (SocketTimeoutException e) {
                    n = 0;
                }
                long now = System.currentTimeMillis();
                if (n < 0) return "캐스터가 연결을 닫았습니다";
                if (n > 0) {
                    lastData = now;
                    onRtcm(buf, n);
                } else if (now - lastData > NTRIP_IDLE_LIMIT_MS) {
                    return NTRIP_IDLE_LIMIT_MS / 1000 + "초 동안 보정 데이터가 없습니다"
                            + (ggaSource() == null ? " (F9P · 휴대폰 위치가 없어 GGA를 못 보냄)" : "");
                }
                if (now - lastGgaSent > GGA_INTERVAL_MS) {
                    sendGga(out);
                    lastGgaSent = now;
                }
            }
            return "연결 끊음";
        } finally {
            ntripSocket = null;
        }
    }

    private static String explain(String first) {
        if (first.contains(" 401")) return "아이디 또는 비밀번호가 틀렸습니다 (" + first + ")";
        if (first.startsWith("SOURCETABLE")) return "마운트포인트를 찾지 못했습니다";
        return "캐스터 응답: " + first;
    }

    /** 캐스터에 보낼 GGA: 위치가 잡힌 F9P GGA, 없으면 휴대폰 위치, 둘 다 없으면 null. */
    private String ggaSource() {
        String g = lastGga;
        String[] f = g == null ? null : Nmea.split(g);
        if (f != null && f.length >= 7 && !f[6].isEmpty() && !f[6].equals("0")) return g;
        return phoneGga;
    }

    private void sendGga(OutputStream out) throws IOException {
        String g = ggaSource();
        if (g == null) return;
        out.write((g + "\r\n").getBytes(StandardCharsets.ISO_8859_1));
        out.flush();
    }

    private void setPhoneGga(Location l) {
        phoneGga = Nmea.gga(l.getTime(), l.getLatitude(), l.getLongitude(), l.hasAltitude() ? l.getAltitude() : 0);
    }

    private void onRtcm(byte[] buf, int n) {
        rtcmTotal += n;
        boolean recorded;
        synchronized (this) {
            recorded = rec != null;
            if (recorded) {
                try {
                    rec.rtcm.write(buf, 0, n);
                    rec.rtcmBytes += n;
                } catch (IOException e) {
                    rec.note = "RTCM 파일 쓰기 실패: " + e.getMessage();
                }
            }
        }
        // 휴대폰 GPS 칩에는 보정을 넣을 수 없으므로, 갈 곳은 F9P와 파일 두 곳뿐이다
        boolean f9p = usbConnected();
        boolean forward = forwardToF9p && f9p;
        if (forward) sendToF9p(buf, n);
        setNtrip("수신 중 · 누적 " + rtcmTotal + " bytes · " + (forward ? "F9P에 전달 중" : f9p ? "F9P에 전달 안 함" : "F9P 없음")
                + " · " + (recorded ? "파일에 기록 중" : "녹화 안 함 (파일 기록 없음)"), false);
    }

    private static String readLine(InputStream in) throws IOException {
        StringBuilder sb = new StringBuilder();
        for (int c; (c = in.read()) != '\n'; ) {
            if (c < 0) throw new IOException("응답 없이 연결이 닫혔습니다");
            if (c != '\r' && sb.length() < 1024) sb.append((char) c);
        }
        return sb.toString();
    }

    // =====================================================================
    // 녹화
    // =====================================================================

    /** 녹화를 시작한다. 실패하면 이유를, 성공하면 null을 돌려준다. */
    synchronized String startRecording(Context ctx, boolean rtk, boolean usePhone) {
        if (rec != null) return null;
        try {
            rec = new Session(ctx.getContentResolver(), rtk, usePhone);
        } catch (IOException e) {
            return "파일을 만들지 못했습니다: " + e.getMessage();
        }
        lastResult = null;
        sessionNumber++;
        if (usePhone) startPhoneLocation(ctx);
        ctx.startForegroundService(new Intent(ctx, RecorderService.class));
        return null;
    }

    /** 녹화를 끝낸다. 휴대폰 원시 측정값을 기록했으면 별도 스레드에서 위치를 계산해 결과 문장에 붙인다. GT 가 null 이면 오차는 빼고 보여 준다. */
    synchronized void stopRecording(Context ctx, Double gtLat, Double gtLon) {
        if (rec == null) return;
        String last = rec.assembler.flush();
        if (last != null) addF9pRow(last);
        LocationManager lm = ctx.getSystemService(LocationManager.class);
        if (locationListener != null) {
            lm.removeUpdates(locationListener);
            locationListener = null;
        }
        if (rawCallback != null) {
            lm.unregisterGnssMeasurementsCallback(rawCallback);
            rawCallback = null;
        }
        if (navCallback != null) {
            lm.unregisterGnssNavigationMessageCallback(navCallback);
            navCallback = null;
        }
        rec.closeAll();
        lastResult = "녹화 종료 · " + duration(rec) + " · F9P " + rec.f9pRows + "행 · 휴대폰 " + rec.phoneRows
                + "행 · RTCM " + rec.rtcmBytes + " bytes · ADR " + rec.adrTotal + "건 · 궤도 메시지 " + navTotal(rec) + "건"
                + "\n저장 위치: 내 파일 > 다운로드 > gnss-recorder";
        if (rec.rawUri != null && rec.navUri != null) {
            String summary = lastResult;
            int session = sessionNumber;
            Session done = rec;
            Context app = ctx.getApplicationContext();
            lastResult = summary + "\n위치 계산 중…";
            new Thread(() -> computePosition(app, done, summary, session, gtLat, gtLon), "phone-position").start();
        }
        rec = null;
        ctx.stopService(new Intent(ctx, RecorderService.class));
    }

    /** 닫힌 녹화 파일을 다시 읽어 위치를 계산하고, 같은 녹화의 결과 문장 뒤에 붙인다. */
    private void computePosition(Context ctx, Session s, String summary, int session, Double gtLat, Double gtLon) {
        String text;
        try {
            ContentResolver cr = ctx.getContentResolver();
            PhonePositioner.Result r = PhonePositioner.run(readLines(cr, s.rawUri), readLines(cr, s.navUri),
                    readBytes(cr, s.rtcmUri), gtLat, gtLon);
            text = PhonePositioner.describe(r) + chipsetError(s.lastPhone, gtLat, gtLon);
        } catch (IOException e) {
            text = "위치 계산 실패: 파일을 읽지 못했습니다 (" + e.getMessage() + ")";
        } catch (RuntimeException e) {
            text = "위치 계산 실패: " + e.getMessage();
        }
        synchronized (this) {
            if (rec == null && session == sessionNumber) lastResult = summary + "\n" + text;
        }
    }

    /** 비교용: 휴대폰 칩셋 마지막 위치의 GT 오차. */
    private static String chipsetError(String lastPhoneRow, Double gtLat, Double gtLon) {
        if (lastPhoneRow == null || gtLat == null || gtLon == null) return "";
        String[] c = lastPhoneRow.split(",", -1);
        double[] en = PhonePositioner.horizontalOffset(gtLat, gtLon, Double.parseDouble(c[1]), Double.parseDouble(c[2]));
        return String.format(Locale.US, "\n(비교) 휴대폰 칩셋 마지막 위치 GT 오차 %.2f m (동 %+.2f, 북 %+.2f)",
                Math.hypot(en[0], en[1]), en[0], en[1]);
    }

    private static List<String> readLines(ContentResolver cr, Uri uri) throws IOException {
        List<String> out = new ArrayList<>();
        try (InputStream in = cr.openInputStream(uri)) {
            if (in == null) throw new IOException(uri + " 를 열 수 없습니다");
            BufferedReader br = new BufferedReader(new InputStreamReader(in, StandardCharsets.US_ASCII));
            for (String line; (line = br.readLine()) != null; ) out.add(line);
        }
        return out;
    }

    private static byte[] readBytes(ContentResolver cr, Uri uri) throws IOException {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        try (InputStream in = cr.openInputStream(uri)) {
            if (in == null) throw new IOException(uri + " 를 열 수 없습니다");
            byte[] buf = new byte[8192];
            for (int n; (n = in.read(buf)) > 0; ) out.write(buf, 0, n);
        }
        return out.toByteArray();
    }

    synchronized boolean recording() {
        return rec != null;
    }

    private void startPhoneLocation(Context ctx) {
        if (ctx.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            rec.note = "위치 권한이 없어 기록하지 못합니다";
            return;
        }
        // 안드로이드 10(API 29)에서는 기본 구현이 없는 메서드까지 모두 구현해야 한다
        locationListener = new LocationListener() {
            @Override
            public void onLocationChanged(Location l) {
                onPhoneLocation(l);
            }

            @Override
            public void onStatusChanged(String provider, int status, Bundle extras) {
            }

            @Override
            public void onProviderEnabled(String provider) {
            }

            @Override
            public void onProviderDisabled(String provider) {
            }
        };
        LocationManager lm = ctx.getSystemService(LocationManager.class);
        lm.requestLocationUpdates(LocationManager.GPS_PROVIDER, 0, 0, locationListener, Looper.getMainLooper());

        rawCallback = new GnssMeasurementsEvent.Callback() {
            @Override
            public void onGnssMeasurementsReceived(GnssMeasurementsEvent e) {
                onRaw(e);
            }

            @Override
            public void onStatusChanged(int status) {
                onRawStatus(status);
            }
        };
        boolean ok;
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            // 개발자 옵션 "전체 GNSS 측정 강제" 대신 앱이 직접 요청한다. 꺼져 있으면 듀티 사이클 때문에 ADR이 자주 끊긴다
            GnssMeasurementRequest req = new GnssMeasurementRequest.Builder().setFullTracking(true).build();
            ok = lm.registerGnssMeasurementsCallback(req, ctx.getMainExecutor(), rawCallback);
        } else {
            ok = lm.registerGnssMeasurementsCallback(rawCallback, new Handler(Looper.getMainLooper()));
        }
        if (!ok) rec.rawNote = "원시 측정값을 등록하지 못했습니다";

        navCallback = new GnssNavigationMessage.Callback() {
            @Override
            public void onGnssNavigationMessageReceived(GnssNavigationMessage m) {
                onNav(m);
            }

            @Override
            public void onStatusChanged(int status) {
                onNavStatus(status);
            }
        };
        if (!lm.registerGnssNavigationMessageCallback(navCallback, new Handler(Looper.getMainLooper()))) {
            rec.navNote = "궤도 메시지를 등록하지 못했습니다";
        }
    }

    private synchronized void onNav(GnssNavigationMessage m) {
        if (rec == null || rec.nav == null) return;
        StringBuilder sb = new StringBuilder("Nav,").append(System.currentTimeMillis()).append(',').append(m.getSvid())
                .append(',').append(m.getType()).append(',').append(m.getStatus()).append(',').append(m.getMessageId())
                .append(',').append(m.getSubmessageId());
        for (byte b : m.getData()) sb.append(',').append(b);
        write(rec.nav, sb.append('\n').toString());
        int sys = m.getType() >> 8;
        rec.navCount[sys > 0 && sys < NAV_SYSTEMS.length ? sys : 0]++;
        rec.lastNavMs = SystemClock.elapsedRealtime();
    }

    private synchronized void onNavStatus(int status) {
        if (rec == null) return;
        if (status == GnssNavigationMessage.Callback.STATUS_NOT_SUPPORTED) rec.navNote = "이 기기는 궤도 메시지를 지원하지 않습니다";
        else if (status == GnssNavigationMessage.Callback.STATUS_LOCATION_DISABLED) rec.navNote = "위치(GPS)가 꺼져 있습니다";
    }

    private synchronized void onRaw(GnssMeasurementsEvent e) {
        if (rec == null || rec.raw == null) return;
        GnssClock clock = e.getClock();
        long utc = System.currentTimeMillis();
        int adr = 0;
        StringBuilder sb = new StringBuilder();
        for (GnssMeasurement m : e.getMeasurements()) {
            sb.append(rawLine(utc, clock, m)).append('\n');
            if ((m.getAccumulatedDeltaRangeState() & GnssMeasurement.ADR_STATE_VALID) != 0) adr++;
        }
        write(rec.raw, sb.toString());
        rec.rawEpochs++;
        rec.lastRawMs = SystemClock.elapsedRealtime();
        rec.rawSats = e.getMeasurements().size();
        rec.rawAdr = adr;
        rec.adrTotal += adr;
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.UPSIDE_DOWN_CAKE) rec.fullTracking = e.isFullTracking();
    }

    private synchronized void onRawStatus(int status) {
        if (rec == null) return;
        if (status == GnssMeasurementsEvent.Callback.STATUS_NOT_SUPPORTED) rec.rawNote = "이 기기는 원시 측정값을 지원하지 않습니다";
        else if (status == GnssMeasurementsEvent.Callback.STATUS_LOCATION_DISABLED) rec.rawNote = "위치(GPS)가 꺼져 있습니다";
        else if (status == GnssMeasurementsEvent.Callback.STATUS_NOT_ALLOWED) rec.rawNote = "원시 측정값 권한이 없습니다";
    }

    /** 측정값 하나 → GnssLogger Raw 한 줄. 값이 없으면 빈 칸. */
    @SuppressWarnings("deprecation") // AGC는 API 33부터 다른 API로 옮겨졌지만 GnssLogger 열을 맞추려고 쓴다
    private static String rawLine(long utc, GnssClock c, GnssMeasurement m) {
        boolean api30 = Build.VERSION.SDK_INT >= Build.VERSION_CODES.R;
        return String.join(",", "Raw", String.valueOf(utc), String.valueOf(c.getTimeNanos()),
                c.hasLeapSecond() ? String.valueOf(c.getLeapSecond()) : "",
                c.hasTimeUncertaintyNanos() ? String.valueOf(c.getTimeUncertaintyNanos()) : "",
                c.hasFullBiasNanos() ? String.valueOf(c.getFullBiasNanos()) : "",
                c.hasBiasNanos() ? String.valueOf(c.getBiasNanos()) : "",
                c.hasBiasUncertaintyNanos() ? String.valueOf(c.getBiasUncertaintyNanos()) : "",
                c.hasDriftNanosPerSecond() ? String.valueOf(c.getDriftNanosPerSecond()) : "",
                c.hasDriftUncertaintyNanosPerSecond() ? String.valueOf(c.getDriftUncertaintyNanosPerSecond()) : "",
                String.valueOf(c.getHardwareClockDiscontinuityCount()),
                String.valueOf(m.getSvid()), String.valueOf(m.getTimeOffsetNanos()), String.valueOf(m.getState()),
                String.valueOf(m.getReceivedSvTimeNanos()), String.valueOf(m.getReceivedSvTimeUncertaintyNanos()),
                String.valueOf(m.getCn0DbHz()), String.valueOf(m.getPseudorangeRateMetersPerSecond()),
                String.valueOf(m.getPseudorangeRateUncertaintyMetersPerSecond()),
                String.valueOf(m.getAccumulatedDeltaRangeState()), String.valueOf(m.getAccumulatedDeltaRangeMeters()),
                String.valueOf(m.getAccumulatedDeltaRangeUncertaintyMeters()),
                m.hasCarrierFrequencyHz() ? String.valueOf(m.getCarrierFrequencyHz()) : "",
                "", "", "", // CarrierCycles · CarrierPhase · CarrierPhaseUncertainty: 폐기된 값이라 비운다 (ADR이 대신한다)
                String.valueOf(m.getMultipathIndicator()),
                m.hasSnrInDb() ? String.valueOf(m.getSnrInDb()) : "",
                String.valueOf(m.getConstellationType()),
                m.hasAutomaticGainControlLevelDb() ? String.valueOf(m.getAutomaticGainControlLevelDb()) : "",
                api30 && m.hasBasebandCn0DbHz() ? String.valueOf(m.getBasebandCn0DbHz()) : "",
                api30 && m.hasFullInterSignalBiasNanos() ? String.valueOf(m.getFullInterSignalBiasNanos()) : "",
                api30 && m.hasFullInterSignalBiasUncertaintyNanos() ? String.valueOf(m.getFullInterSignalBiasUncertaintyNanos()) : "",
                api30 && m.hasSatelliteInterSignalBiasNanos() ? String.valueOf(m.getSatelliteInterSignalBiasNanos()) : "",
                api30 && m.hasSatelliteInterSignalBiasUncertaintyNanos() ? String.valueOf(m.getSatelliteInterSignalBiasUncertaintyNanos()) : "",
                m.hasCodeType() ? m.getCodeType() : "",
                c.hasElapsedRealtimeNanos() ? String.valueOf(c.getElapsedRealtimeNanos()) : "");
    }

    private synchronized void onPhoneLocation(Location l) {
        setPhoneGga(l);
        if (rec == null || rec.phone == null) return;
        String row = Nmea.phoneRow(l.getTime(), l.getLatitude(), l.getLongitude(),
                l.hasAccuracy() ? l.getAccuracy() : null, l.hasSpeed() ? l.getSpeed() : null,
                l.hasBearing() ? l.getBearing() : null);
        write(rec.phone, row + "\n");
        rec.phoneRows++;
        rec.lastPhone = row;
    }

    private void addF9pRow(String row) {
        write(rec.f9p, row + "\n");
        rec.f9pRows++;
        rec.lastF9p = row;
    }

    private void write(OutputStream os, String text) {
        try {
            os.write(text.getBytes(StandardCharsets.US_ASCII));
        } catch (IOException e) {
            rec.note = "파일 쓰기 실패: " + e.getMessage();
        }
    }

    /** 1초마다 화면이 부른다. 녹화 중이면 버퍼를 파일에 내려 쓰고 상태 문장을 돌려준다. */
    synchronized String recordingText() {
        if (rec == null) return lastResult != null ? lastResult : "대기 중";
        try {
            rec.flushAll();
        } catch (IOException e) {
            rec.note = "파일 쓰기 실패: " + e.getMessage();
        }
        String g = ggaText;
        return "녹화 중 (" + (rec.rtk ? "RTK 적용" : "RTK 미적용") + ") · " + duration(rec) + "\n"
                + "F9P    : " + (rec.lastF9p != null ? latest(rec.lastF9p) : "위치 없음" + (g != null ? " (" + g + ")" : "")) + "\n"
                + "휴대폰 : " + (rec.lastPhone != null ? latest(rec.lastPhone) : !rec.usePhone ? "기록 안 함" : "위치 대기 중") + "\n"
                + "원시측정: " + rawText(rec) + "\n"
                + "궤도메시지: " + navText(rec) + "\n"
                + "F9P " + rec.f9pRows + "행 · 휴대폰 " + rec.phoneRows + "행 · RTCM " + rec.rtcmBytes + " bytes"
                + (rec.note != null ? "\n" + rec.note : "");
    }

    /** 녹화 경과 시간 "12분 34초". */
    private static String duration(Session s) {
        long sec = (SystemClock.elapsedRealtime() - s.startMs) / 1000;
        return String.format(Locale.US, "%d분 %02d초", sec / 60, sec % 60);
    }

    private static long navTotal(Session s) {
        long n = 0;
        for (long c : s.navCount) n += c;
        return n;
    }

    /** 궤도 메시지: 시스템별 누적 건수 · 받은 지 몇 초. 아직 없으면 대기 또는 미지원 안내. */
    private static String navText(Session s) {
        if (s.nav == null) return "기록 안 함";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < s.navCount.length; i++) {
            if (s.navCount[i] > 0) sb.append(sb.length() > 0 ? " · " : "").append(NAV_SYSTEMS[i]).append(' ').append(s.navCount[i]);
        }
        if (sb.length() == 0) return s.navNote != null ? s.navNote : "대기 중 (위성 신호가 강해야 들어옴)";
        sb.append(String.format(Locale.US, " · %.1f초 전", (SystemClock.elapsedRealtime() - s.lastNavMs) / 1000.0));
        return sb.toString();
    }

    /** 마지막 원시 측정값 묶음: 위성 수 · ADR 유효 위성 수 · 받은 지 몇 초. */
    private static String rawText(Session s) {
        if (s.raw == null) return "기록 안 함";
        if (s.rawEpochs == 0) return s.rawNote != null ? s.rawNote : "측정값 대기 중";
        double ago = (SystemClock.elapsedRealtime() - s.lastRawMs) / 1000.0;
        return String.format(Locale.US, "위성 %d · ADR 유효 %d · %.1f초 전 · ADR 누적 %d건%s",
                s.rawSats, s.rawAdr, ago, s.adrTotal,
                s.fullTracking == null ? "" : s.fullTracking ? " · 전체 추적" : " · 전체 추적 꺼짐(ADR 끊길 수 있음)")
                + (s.rawNote != null ? " · " + s.rawNote : "");
    }

    /** CSV 행 → "위도, 경도 (±정확도 m) · n초 전". */
    private static String latest(String row) {
        String[] c = row.split(",", -1);
        double ago = Math.max(0, System.currentTimeMillis() / 1000.0 - Double.parseDouble(c[0]));
        return String.format(Locale.US, "%.7f, %.7f (±%s m) · %.1f초 전",
                Double.parseDouble(c[1]), Double.parseDouble(c[2]), c[3].isEmpty() ? "?" : c[3], ago);
    }

    // =====================================================================

    private static boolean sleepQuietly(long ms) {
        try {
            Thread.sleep(ms);
            return true;
        } catch (InterruptedException e) {
            return false;
        }
    }

    private static void closeQuietly(Socket s) {
        try {
            if (s != null) s.close();
        } catch (IOException ignored) {
            // 이미 닫힌 소켓
        }
    }
}
