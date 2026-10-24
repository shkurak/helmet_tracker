package mavicfinder.hackrftx;

import android.app.Activity;
import android.app.PendingIntent;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.Manifest;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.text.InputType;
import android.util.Log;
import android.view.WindowManager;
import android.view.inputmethod.EditorInfo;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.RadioButton;
import android.widget.RadioGroup;
import android.widget.SeekBar;
import android.widget.TextView;

import java.util.Locale;

// CW or Mavic-like 9 MHz bursts at an adjustable frequency (default 5819.5 MHz), TX VGA gain and RF amp on screen;
// optional field log of what is transmitted, the GPS track and the accelerometer (SessionLog).
// Sweep mode steps the running TX through a frequency list on its own clock (fixed dwell, endless loop), so the
// receiver can follow it without a link to the phone.
public class MainActivity extends Activity {
    static final String TAG = "HackrfTx";
    static final String ACTION_PERMISSION = "mavicfinder.hackrftx.USB_PERMISSION";

    UsbManager usb;
    HackRF hackrf;
    TextView status, gainLabel, rateLabel, logLabel;
    EditText freq;
    SeekBar gain;
    CheckBox amp, sweep;
    EditText sweepSpec, sweepDwell;
    String sweepBase;  // the frequency field before the sweep, put back when it stops
    double[] sweepList;
    int sweepIdx, dwellMs;
    long sweepNext;  // uptime of the next step, 0 = start the clock now
    RadioGroup mode;
    RadioButton modeCw, modeBursts;
    final Signal cw = Signal.cw(), bursts = Signal.mavicBursts(10_000_000, 10_000_000);
    Button startStop, logButton;
    SessionLog session;
    double lastMbps;
    final Handler ui = new Handler(Looper.getMainLooper());
    long lastBytes, lastT;

    final BroadcastReceiver usbReceiver = new BroadcastReceiver() {
        @Override public void onReceive(Context c, Intent i) {
            if (UsbManager.ACTION_USB_DEVICE_DETACHED.equals(i.getAction())) {
                closeHackrf();
                log("HackRF detached");
            } else if (i.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)) {
                open(i.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice.class));
            } else {
                log("USB permission denied");
            }
        }
    };

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        buildUi();
        usb = getSystemService(UsbManager.class);
        IntentFilter f = new IntentFilter(ACTION_PERMISSION);
        f.addAction(UsbManager.ACTION_USB_DEVICE_DETACHED);
        registerReceiver(usbReceiver, f, RECEIVER_EXPORTED);  // DETACHED comes from the system
        connect();
        command(getIntent());
        ui.post(this::tick);
    }

    @Override protected void onNewIntent(Intent i) {
        super.onNewIntent(i);
        if (hackrf == null) connect();
        command(i);
    }

    /**
     * Remote control for bench tests (MIUI blocks adb taps, not intents):
     *   adb shell am start -n mavicfinder.hackrftx/.MainActivity --es tx bursts|cw|stop [--ei gain 0-47] [--ez amp false]
     *   adb shell am start -n mavicfinder.hackrftx/.MainActivity --es log start|stop
     *   adb shell am start -n mavicfinder.hackrftx/.MainActivity --es freq 5730  (MHz; retunes a running TX in place)
     *   adb shell am start -n mavicfinder.hackrftx/.MainActivity --es sweep 5730:5870:20 [--ei dwell 500] | --es sweep off
     */
    void command(Intent i) {
        String lg = i.getStringExtra("log");
        if ("start".equals(lg) && session == null) toggleLog();
        if ("stop".equals(lg) && session != null) toggleLog();
        String f = i.getStringExtra("freq");
        if (f != null) {
            freq.setText(f);
            retune();
        }
        String sw = i.getStringExtra("sweep");
        if (sw != null) {
            if (i.hasExtra("dwell")) sweepDwell.setText(String.valueOf(i.getIntExtra("dwell", 500)));
            if (!sw.equals("off")) sweepSpec.setText(sw);
            sweep.setChecked(!sw.equals("off"));  // the listener starts or stops it
        }
        String tx = i.getStringExtra("tx");
        if (tx == null) return;
        if (i.hasExtra("gain")) gain.setProgress(i.getIntExtra("gain", 0));
        if (i.hasExtra("amp")) amp.setChecked(i.getBooleanExtra("amp", false));
        boolean on = hackrf != null && hackrf.isStreaming();
        if (tx.equals("stop")) { if (on) toggleTx(); return; }
        if (on) toggleTx();
        mode.check(tx.equals("bursts") ? 2 : 1);
        toggleTx();
    }

    @Override protected void onDestroy() {
        ui.removeCallbacksAndMessages(null);
        unregisterReceiver(usbReceiver);
        closeHackrf();
        if (session != null) toggleLog();
        super.onDestroy();
    }

    void buildUi() {
        LinearLayout l = new LinearLayout(this);
        l.setOrientation(LinearLayout.VERTICAL);
        l.setPadding(40, 40, 40, 40);

        mode = new RadioGroup(this);
        modeCw = new RadioButton(this);
        modeCw.setText("CW tone (2 Msps)");
        modeCw.setId(1);
        modeBursts = new RadioButton(this);
        modeBursts.setText("Mavic-like 9 MHz bursts, 10 ms frame (10 Msps)");
        modeBursts.setId(2);
        mode.addView(modeCw);
        mode.addView(modeBursts);
        mode.check(1);
        l.addView(mode);

        l.addView(label("Frequency, MHz"));
        freq = new EditText(this);
        freq.setText("5819.5");
        freq.setInputType(InputType.TYPE_CLASS_NUMBER | InputType.TYPE_NUMBER_FLAG_DECIMAL);
        freq.setImeOptions(EditorInfo.IME_ACTION_DONE);
        freq.setOnEditorActionListener((v, id, e) -> { retune(); return false; });
        l.addView(freq);

        gainLabel = label("");
        l.addView(gainLabel);
        gain = new SeekBar(this);
        gain.setMax(47);
        gain.setProgress(0);
        gain.setOnSeekBarChangeListener(new SeekBar.OnSeekBarChangeListener() {
            @Override public void onProgressChanged(SeekBar s, int p, boolean user) { applyLevel(); }
            @Override public void onStartTrackingTouch(SeekBar s) { }
            @Override public void onStopTrackingTouch(SeekBar s) { }
        });
        l.addView(gain);

        amp = new CheckBox(this);
        amp.setText("RF amp (+~10 dB)");
        amp.setOnCheckedChangeListener((v, on) -> applyLevel());
        l.addView(amp);

        sweep = new CheckBox(this);
        sweep.setText("Frequency sweep (start:stop:step MHz, dwell ms)");
        sweep.setOnCheckedChangeListener((v, on) -> { if (on) startSweep(); else stopSweep(); });
        l.addView(sweep);
        LinearLayout row = new LinearLayout(this);
        sweepSpec = new EditText(this);
        sweepSpec.setText("5730:5870:20");
        sweepSpec.setInputType(InputType.TYPE_CLASS_TEXT);
        row.addView(sweepSpec, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 2));
        sweepDwell = new EditText(this);
        sweepDwell.setText("500");
        sweepDwell.setInputType(InputType.TYPE_CLASS_NUMBER);
        row.addView(sweepDwell, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1));
        l.addView(row);

        startStop = new Button(this);
        startStop.setText("Start TX");
        startStop.setOnClickListener(v -> toggleTx());
        l.addView(startStop);

        rateLabel = label("");
        l.addView(rateLabel);

        logButton = new Button(this);
        logButton.setText("Start log");
        logButton.setOnClickListener(v -> toggleLog());
        l.addView(logButton);
        logLabel = label("");
        l.addView(logLabel);
        status = label("");
        l.addView(status);
        setContentView(l);
        gainLabel.setText("TX VGA gain: 0 dB");
    }

    TextView label(String s) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(18);
        t.setPadding(0, 24, 0, 8);
        return t;
    }

    void connect() {
        UsbDevice d = null;
        for (UsbDevice x : usb.getDeviceList().values())
            if (x.getVendorId() == HackRF.VID && x.getProductId() == HackRF.PID) d = x;
        if (d == null) { log("HackRF not found"); return; }
        if (usb.hasPermission(d)) { open(d); return; }
        Intent i = new Intent(ACTION_PERMISSION).setPackage(getPackageName());
        usb.requestPermission(d, PendingIntent.getBroadcast(this, 0, i, PendingIntent.FLAG_MUTABLE));
        log("asking USB permission");
    }

    void open(UsbDevice d) {
        try {
            hackrf = new HackRF(usb, d);
            log("HackRF board " + hackrf.boardId() + ", firmware " + hackrf.version());
        } catch (Exception e) {
            log("open: " + e.getMessage());
        }
    }

    void closeHackrf() {
        if (hackrf != null) { hackrf.close(); hackrf = null; txEvent("closed"); }
        updateButtons();
    }

    long freqHz() {
        return Math.round(Double.parseDouble(freq.getText().toString()) * 1e6);
    }

    void toggleTx() {
        if (hackrf == null) { connect(); return; }
        try {
            if (hackrf.isStreaming()) {
                hackrf.stopTx();
                txEvent("stop");
                log("TX stopped");
                if (session != null) toggleLog();  // one log folder per transmission
            } else {
                // every transmission is logged: start a session if none runs; Stop TX ends it
                if (session == null) toggleLog();
                Signal sig = signal();
                hackrf.startTx(sig, freqHz());
                // the firmware may drop the amp when streaming starts, so the level goes on after
                hackrf.setLevel(gain.getProgress(), amp.isChecked());
                txEvent("start");
                log(String.format("TX %s at %.4f MHz", sig.name, freqHz() / 1e6));
            }
        } catch (Exception e) {
            log("TX: " + e.getMessage());
        }
        updateButtons();
    }

    Signal signal() { return mode.getCheckedRadioButtonId() == 2 ? bursts : cw; }

    // the mode is fixed while transmitting; stop to change it
    void updateButtons() {
        boolean on = hackrf != null && hackrf.isStreaming();
        startStop.setText(on ? "Stop TX" : "Start TX");
        modeCw.setEnabled(!on);
        modeBursts.setEnabled(!on);
    }

    void retune() {
        if (hackrf == null || !hackrf.isStreaming()) return;
        try {
            hackrf.tune(freqHz());
            txEvent("retune");
            log(String.format("retuned to %.4f MHz", freqHz() / 1e6));
        } catch (Exception e) {
            log("tune: " + e.getMessage());
        }
    }

    void startSweep() {
        try {
            String[] p = sweepSpec.getText().toString().split(":");
            double a = Double.parseDouble(p[0]), b = Double.parseDouble(p[1]), step = Double.parseDouble(p[2]);
            int n = (int) Math.floor((b - a) / step + 1e-6) + 1;
            if (step <= 0 || n < 1 || n > 1000) throw new NumberFormatException("bad range");
            sweepList = new double[n];
            for (int k = 0; k < n; k++) sweepList[k] = a + k * step;
            dwellMs = Math.max(50, Integer.parseInt(sweepDwell.getText().toString()));
        } catch (RuntimeException e) {
            log("sweep: expected start:stop:step MHz and a dwell in ms");
            sweep.setChecked(false);
            return;
        }
        ui.removeCallbacks(sweepStep);
        sweepBase = freq.getText().toString();
        sweepIdx = 0;
        sweepNext = 0;
        log(String.format("sweep %.1f-%.1f MHz, %d freqs, %d ms each", sweepList[0], sweepList[sweepList.length - 1],
                sweepList.length, dwellMs));
        ui.post(sweepStep);
    }

    void stopSweep() {
        ui.removeCallbacks(sweepStep);
        if (sweepBase == null) return;
        freq.setText(sweepBase);
        sweepBase = null;
        retune();
        log("sweep stopped");
    }

    // One step per dwell, on the main thread. Scheduled on absolute time so the period does not drift; only tunes
    // while streaming (TX can be started after the sweep). No status line per step: it would flood the screen.
    final Runnable sweepStep = new Runnable() {
        @Override public void run() {
            long now = SystemClock.uptimeMillis();
            if (sweepNext == 0 || now - sweepNext > dwellMs) sweepNext = now;  // first step, or fell behind
            freq.setText(String.format(Locale.US, "%.3f", sweepList[sweepIdx]));
            if (hackrf != null && hackrf.isStreaming()) {
                try {
                    hackrf.tune(freqHz());
                    txEvent("sweep");
                } catch (Exception e) {
                    log("tune: " + e.getMessage());
                }
            }
            sweepIdx = (sweepIdx + 1) % sweepList.length;
            sweepNext += dwellMs;
            ui.postAtTime(this, sweepNext);
        }
    };

    void applyLevel() {
        gainLabel.setText("TX VGA gain: " + gain.getProgress() + " dB");
        if (hackrf == null || !hackrf.isStreaming()) return;
        try {
            hackrf.setLevel(gain.getProgress(), amp.isChecked());
            txEvent("level");
            Log.i(TAG, "level " + gain.getProgress() + " dB, amp " + amp.isChecked());
        } catch (Exception e) {
            log("level: " + e.getMessage());
        }
    }

    // Once a second: actual USB throughput against what the signal needs (2 bytes per sample), stream errors, and a
    // status row in the session log.
    void tick() {
        long now = System.nanoTime();
        lastMbps = 0;
        if (hackrf != null) {
            long bytes = hackrf.bytesSent.get();
            if (hackrf.isStreaming() && lastT != 0) {
                double mbps = (bytes - lastBytes) / ((now - lastT) / 1e9) / 1e6;
                lastMbps = mbps;
                double need = 2 * hackrf.signal.rate / 1e6;
                rateLabel.setText(String.format("USB stream: %.2f MB/s (needs %.2f)", mbps, need));
                Log.i(TAG, String.format("stream %.2f MB/s", mbps));
            } else {
                rateLabel.setText("");
            }
            if (hackrf.streamError != null) {
                log("stream stopped: " + hackrf.streamError);
                hackrf.streamError = null;
                txEvent("stream_error");
                updateButtons();
            }
            lastBytes = bytes;
        }
        lastT = now;
        if (session != null) {
            txEvent("status");
            session.flush();
            logLabel.setText(String.format("Logging %s\nGPS: %s", session.dir.getName(),
                    session.fixes == 0 ? "no fix yet" : String.format("%d fixes, last +-%.0f m", session.fixes,
                            session.lastAccuracy)));
        }
        ui.postDelayed(this::tick, 1000);
    }

    /** One row in tx.csv with the current settings; the frequency is what the user set, before HackRF clock error. */
    void txEvent(String event) {
        if (session == null) return;
        boolean on = hackrf != null && hackrf.isStreaming();
        long f;
        try { f = freqHz(); } catch (NumberFormatException e) { f = 0; }
        session.tx(event, on ? hackrf.signal : signal(), f, gain.getProgress(), amp.isChecked(), on, lastMbps);
    }

    void toggleLog() {
        if (session != null) {
            txEvent("log_stop");
            session.close();
            log("log saved: " + session.dir);
            session = null;
            logButton.setText("Start log");
            logLabel.setText("");
            return;
        }
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(new String[]{Manifest.permission.ACCESS_FINE_LOCATION,
                    Manifest.permission.ACCESS_COARSE_LOCATION}, 1);  // the log starts once answered
            return;
        }
        try {
            session = new SessionLog(this);
            txEvent("log_start");
            logButton.setText("Stop log");
            log("logging to " + session.dir);
        } catch (Exception e) {
            log("log: " + e.getMessage());
        }
    }

    @Override public void onRequestPermissionsResult(int code, String[] perms, int[] results) {
        if (results.length == 0 || results[0] != PackageManager.PERMISSION_GRANTED) log("no location permission: no GPS in the log");
        if (session == null) {
            try {
                session = new SessionLog(this);
                txEvent("log_start");
                logButton.setText("Stop log");
                log("logging to " + session.dir);
            } catch (Exception e) {
                log("log: " + e.getMessage());
            }
        }
    }

    void log(String s) {
        Log.i(TAG, s);
        runOnUiThread(() -> status.append(s + "\n"));
    }
}
