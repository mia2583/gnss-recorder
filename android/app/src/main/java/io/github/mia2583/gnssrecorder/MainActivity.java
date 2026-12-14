package io.github.mia2583.gnssrecorder;

import android.Manifest;
import android.app.Activity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.graphics.Typeface;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.InputType;
import android.view.View;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.RadioButton;
import android.widget.RadioGroup;
import android.widget.ScrollView;
import android.widget.TextView;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

/** 화면: F9P 연결, 보정(NTRIP) 연결, 녹화 시작·종료. 상태는 1초마다 Recorder에서 읽어 온다. */
public class MainActivity extends Activity {
    private static final String ACTION_USB_PERMISSION = "io.github.mia2583.gnssrecorder.USB_PERMISSION";
    private static final int UBLOX_VID = 0x1546;
    private static final Set<Integer> ZED_PIDS = Set.of(0x01a9, 0x01a8, 0x01a7);
    private static final int ERROR_COLOR = Color.rgb(0xb0, 0x00, 0x20);

    private final Recorder r = Recorder.I;
    private final Handler handler = new Handler(Looper.getMainLooper());
    private SharedPreferences prefs;

    private TextView usbStatus;
    private TextView ntripStatus;
    private TextView recStatus;
    private Button usbButton;
    private Button ntripButton;
    private Button startButton;
    private Button stopButton;
    private RadioButton rtk;
    private RadioButton noRtk;
    private CheckBox usePhone;
    private EditText host;
    private EditText port;
    private EditText mount;
    private EditText user;
    private EditText pass;
    private EditText gt;

    private final BroadcastReceiver usbReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context context, Intent intent) {
            UsbDevice dev = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
            if (ACTION_USB_PERMISSION.equals(intent.getAction())) {
                if (intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false) && dev != null) connectUsb(dev);
                else r.closeUsb("USB 사용 권한을 받지 못했습니다");
            } else if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(intent.getAction()) && dev != null && isZed(dev)) {
                r.closeUsb("F9P 연결이 끊겼습니다");
            }
        }
    };

    private final Runnable tick = new Runnable() {
        @Override
        public void run() {
            refresh();
            handler.postDelayed(this, 1000);
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        prefs = getSharedPreferences("ntrip", MODE_PRIVATE);
        setContentView(buildLayout());

        IntentFilter filter = new IntentFilter(ACTION_USB_PERMISSION);
        filter.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        if (Build.VERSION.SDK_INT >= 33) registerReceiver(usbReceiver, filter, RECEIVER_NOT_EXPORTED);
        else registerReceiver(usbReceiver, filter);

        requestNeededPermissions();
        onUsbAttached(getIntent());
    }

    @Override
    protected void onNewIntent(Intent intent) {
        super.onNewIntent(intent);
        onUsbAttached(intent);
    }

    @Override
    protected void onResume() {
        super.onResume();
        handler.post(tick);
    }

    @Override
    protected void onPause() {
        handler.removeCallbacks(tick);
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        unregisterReceiver(usbReceiver);
        super.onDestroy();
    }

    // ---------- 권한 ----------

    private void requestNeededPermissions() {
        List<String> need = new ArrayList<>();
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            need.add(Manifest.permission.ACCESS_FINE_LOCATION);
            need.add(Manifest.permission.ACCESS_COARSE_LOCATION);
        }
        if (Build.VERSION.SDK_INT >= 33
                && checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED) {
            need.add(Manifest.permission.POST_NOTIFICATIONS);
        }
        if (!need.isEmpty()) requestPermissions(need.toArray(new String[0]), 1);
    }

    // ---------- F9P ----------

    private static boolean isZed(UsbDevice d) {
        return d.getVendorId() == UBLOX_VID && ZED_PIDS.contains(d.getProductId());
    }

    /** F9P를 꽂아서 앱이 열렸으면 바로 연결한다 (그 경우 권한은 이미 받은 상태). */
    private void onUsbAttached(Intent intent) {
        if (!UsbManager.ACTION_USB_DEVICE_ATTACHED.equals(intent.getAction())) return;
        UsbDevice dev = intent.getParcelableExtra(UsbManager.EXTRA_DEVICE);
        if (dev != null && isZed(dev) && !r.usbConnected()) connectUsb(dev);
    }

    private void onUsbButton() {
        UsbManager um = getSystemService(UsbManager.class);
        UsbDevice found = null;
        for (UsbDevice d : um.getDeviceList().values()) if (isZed(d)) found = d;
        if (found == null) {
            r.closeUsb("F9P를 찾지 못했습니다. OTG 연결을 확인하세요");
        } else if (um.hasPermission(found)) {
            connectUsb(found);
        } else {
            Intent i = new Intent(ACTION_USB_PERMISSION).setPackage(getPackageName());
            um.requestPermission(found, PendingIntent.getBroadcast(this, 0, i, PendingIntent.FLAG_MUTABLE));
        }
        refresh();
    }

    private void connectUsb(UsbDevice dev) {
        String err = r.connectUsb(getSystemService(UsbManager.class), dev);
        if (err != null) r.closeUsb("연결 실패: " + err);
        refresh();
    }

    // ---------- NTRIP ----------

    private void onNtripButton() {
        if (r.ntripRunning()) {
            r.stopNtrip();
        } else {
            int p;
            try {
                p = Integer.parseInt(port.getText().toString().trim());
            } catch (NumberFormatException e) {
                r.ntripStatus = "포트는 숫자로 입력하세요 (예: 2101)";
                r.ntripError = true;
                refresh();
                return;
            }
            saveFields();
            r.startNtrip(this, text(host), p, text(mount).replaceFirst("^/", ""), text(user), pass.getText().toString());
        }
        refresh();
    }

    // ---------- 녹화 ----------

    private void onStartRecording() {
        String err = r.startRecording(this, rtk.isChecked(), usePhone.isChecked());
        if (err != null) {
            recStatus.setText(err);
            recStatus.setTextColor(ERROR_COLOR);
        }
        refresh();
    }

    private void onStopRecording() {
        prefs.edit().putString("gt", text(gt)).apply();
        double[] ll = parseLatLon(text(gt));
        r.stopRecording(this, ll == null ? null : ll[0], ll == null ? null : ll[1]);
        refresh();
    }

    // ---------- 화면 ----------

    private void refresh() {
        show(usbStatus, r.usbStatus, r.usbError);
        show(ntripStatus, r.ntripStatus, r.ntripError);
        show(recStatus, r.recordingText(), false);
        boolean recording = r.recording();
        usbButton.setEnabled(!r.usbConnected());
        ntripButton.setText(r.ntripRunning() ? "보정 끊기" : "보정 연결");
        startButton.setEnabled(!recording);
        stopButton.setEnabled(recording);
        rtk.setEnabled(!recording);
        noRtk.setEnabled(!recording);
        usePhone.setEnabled(!recording);
        gt.setEnabled(!recording);
    }

    private static void show(TextView tv, String text, boolean error) {
        tv.setText(text);
        tv.setTextColor(error ? ERROR_COLOR : Color.DKGRAY);
    }

    /** "위도, 경도" 를 읽는다. 비었거나 잘못되면 null (오차 계산을 하지 않는다). */
    static double[] parseLatLon(String s) {
        String[] p = s.split(",");
        if (p.length != 2) return null;
        try {
            double lat = Double.parseDouble(p[0].trim()), lon = Double.parseDouble(p[1].trim());
            return Math.abs(lat) <= 90 && Math.abs(lon) <= 180 ? new double[]{lat, lon} : null;
        } catch (NumberFormatException e) {
            return null;
        }
    }

    private static String text(EditText e) {
        return e.getText().toString().trim();
    }

    private void saveFields() {
        prefs.edit()
                .putString("host", text(host)).putString("port", text(port)).putString("mount", text(mount))
                .putString("user", text(user)).putString("pass", pass.getText().toString())
                .putBoolean("rtk", rtk.isChecked())
                .apply();
    }

    private View buildLayout() {
        LinearLayout col = new LinearLayout(this);
        col.setOrientation(LinearLayout.VERTICAL);
        int pad = dp(16);
        col.setPadding(pad, pad, pad, pad);

        TextView title = new TextView(this);
        title.setText("GNSS Recorder  v" + BuildConfig.VERSION_NAME);
        title.setTextSize(20);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        col.addView(title);

        section(col, "1. F9P 연결 (USB OTG)");
        usbButton = button(col, "F9P 연결", v -> onUsbButton());
        usbStatus = status(col);

        section(col, "2. RTK 보정 (NTRIP)");
        RadioGroup modes = new RadioGroup(this);
        rtk = new RadioButton(this);
        rtk.setText("RTK 적용 — 보정 데이터를 F9P에 전달");
        rtk.setId(View.generateViewId());
        noRtk = new RadioButton(this);
        noRtk.setText("RTK 미적용 — 보정 데이터는 파일로만 기록");
        noRtk.setId(View.generateViewId());
        modes.addView(rtk);
        modes.addView(noRtk);
        modes.check(prefs.getBoolean("rtk", true) ? rtk.getId() : noRtk.getId());
        r.forwardToF9p = rtk.isChecked();
        modes.setOnCheckedChangeListener((g, id) -> {
            r.forwardToF9p = rtk.isChecked();
            saveFields();
        });
        col.addView(modes);
        // 처음 실행하면 가입 없이 쓸 수 있는 서울시 캐스터로 채운다
        host = field(col, "캐스터 주소 (http:// 없이)", prefs.getString("host", "gnss.eseoul.go.kr"), InputType.TYPE_CLASS_TEXT);
        port = field(col, "포트", prefs.getString("port", "2101"), InputType.TYPE_CLASS_NUMBER);
        mount = field(col, "마운트포인트", prefs.getString("mount", "SONP-RTCM32"), InputType.TYPE_CLASS_TEXT);
        user = field(col, "아이디", prefs.getString("user", "seoul"), InputType.TYPE_CLASS_TEXT);
        pass = field(col, "비밀번호", prefs.getString("pass", "seoul"),
                InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
        ntripButton = button(col, "보정 연결", v -> onNtripButton());
        ntripStatus = status(col);

        section(col, "3. 녹화");
        usePhone = new CheckBox(this);
        usePhone.setText("휴대폰 자체 GPS · 원시 측정값(ADR) · 궤도 메시지도 기록");
        usePhone.setChecked(true);
        col.addView(usePhone);
        gt = field(col, "GT 위도, 경도 (종료 후 위치 오차 계산용, 비우면 생략)", prefs.getString("gt", ""), InputType.TYPE_CLASS_TEXT);
        LinearLayout row = new LinearLayout(this);
        startButton = button(row, "녹화 시작", v -> onStartRecording());
        stopButton = button(row, "녹화 종료", v -> onStopRecording());
        col.addView(row);
        recStatus = status(col);

        ScrollView scroll = new ScrollView(this);
        scroll.addView(col);
        return scroll;
    }

    private void section(LinearLayout parent, String text) {
        TextView tv = new TextView(this);
        tv.setText(text);
        tv.setTextSize(17);
        tv.setTypeface(Typeface.DEFAULT_BOLD);
        tv.setPadding(0, dp(20), 0, dp(4));
        parent.addView(tv);
    }

    private Button button(LinearLayout parent, String text, View.OnClickListener onClick) {
        Button b = new Button(this);
        b.setText(text);
        b.setOnClickListener(onClick);
        parent.addView(b);
        return b;
    }

    private TextView status(LinearLayout parent) {
        TextView tv = new TextView(this);
        tv.setTypeface(Typeface.MONOSPACE);
        tv.setBackgroundColor(Color.rgb(0xf3, 0xf3, 0xf3));
        tv.setPadding(dp(8), dp(8), dp(8), dp(8));
        parent.addView(tv);
        return tv;
    }

    private EditText field(LinearLayout parent, String label, String value, int inputType) {
        TextView tv = new TextView(this);
        tv.setText(label);
        tv.setPadding(0, dp(6), 0, 0);
        parent.addView(tv);
        EditText e = new EditText(this);
        e.setSingleLine(true);
        e.setInputType(inputType);
        e.setText(value);
        parent.addView(e);
        return e;
    }

    private int dp(int v) {
        return Math.round(v * getResources().getDisplayMetrics().density);
    }
}
