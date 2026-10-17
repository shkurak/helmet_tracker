package mavicfinder.hackrftx;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.location.Location;
import android.location.LocationListener;
import android.location.LocationManager;
import android.os.Looper;
import android.os.SystemClock;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * Field log for walks with the phone and HackRF: one folder per session under
 * /sdcard/Android/data/mavicfinder.hackrftx/files/logs/YYYYmmdd_HHMMSS/ with
 *   tx.csv   what is transmitted: events (start, stop, retune, level) and a status row every second
 *   gps.csv  every GPS fix
 *   acc.csv  raw accelerometer, ~50 Hz (SENSOR_DELAY_GAME), m/s^2 in phone axes, gravity included
 * The first column of every file is t_ms, Unix time in ms on one clock (elapsedRealtime plus a fixed offset taken at
 * the start), so the files line up exactly; gps.csv also keeps the fix's own GPS time. Files are flushed every second.
 */
public class SessionLog implements SensorEventListener, LocationListener {
    final File dir;
    final BufferedWriter tx, gps, acc;
    final long wallMinusElapsedMs = System.currentTimeMillis() - SystemClock.elapsedRealtime();
    final SensorManager sensors;
    final LocationManager location;
    public volatile int fixes;
    public volatile float lastAccuracy;

    public SessionLog(Context c) throws IOException {
        String name = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        dir = new File(c.getExternalFilesDir(null), "logs/" + name);
        if (!dir.mkdirs()) throw new IOException("cannot create " + dir);
        tx = open("tx.csv", "t_ms,event,mode,freq_hz,txvga_db,amp,streaming,usb_mbps");
        gps = open("gps.csv", "t_ms,gps_time_ms,lat,lon,alt_m,acc_m,speed_mps,bearing_deg");
        acc = open("acc.csv", "t_ms,ax,ay,az");
        sensors = c.getSystemService(SensorManager.class);
        location = c.getSystemService(LocationManager.class);
        Sensor a = sensors.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        if (a != null) sensors.registerListener(this, a, SensorManager.SENSOR_DELAY_GAME);
        try {  // the caller has asked for ACCESS_FINE_LOCATION; without it the log runs without GPS
            location.requestLocationUpdates(LocationManager.GPS_PROVIDER, 0, 0, this, Looper.getMainLooper());
        } catch (SecurityException ignored) { }
    }

    BufferedWriter open(String file, String header) throws IOException {
        BufferedWriter w = new BufferedWriter(new FileWriter(new File(dir, file)));
        w.write(header);
        w.newLine();
        return w;
    }

    long nowMs() { return SystemClock.elapsedRealtime() + wallMinusElapsedMs; }

    public synchronized void tx(String event, Signal s, long freqHz, int txvga, boolean amp, boolean streaming,
                                double usbMbps) {
        line(tx, String.format(Locale.US, "%d,%s,%s,%d,%d,%d,%d,%.2f", nowMs(), event,
                s == null ? "" : s.name.replace(',', ' '), freqHz, txvga, amp ? 1 : 0, streaming ? 1 : 0, usbMbps));
    }

    @Override public synchronized void onLocationChanged(Location l) {
        long t = l.getElapsedRealtimeNanos() / 1_000_000 + wallMinusElapsedMs;
        fixes++;
        lastAccuracy = l.getAccuracy();
        line(gps, String.format(Locale.US, "%d,%d,%.7f,%.7f,%.1f,%.1f,%.2f,%.1f", t, l.getTime(), l.getLatitude(),
                l.getLongitude(), l.getAltitude(), l.getAccuracy(), l.getSpeed(), l.getBearing()));
    }

    @Override public synchronized void onSensorChanged(SensorEvent e) {
        long t = e.timestamp / 1_000_000 + wallMinusElapsedMs;  // event time is elapsedRealtimeNanos
        line(acc, String.format(Locale.US, "%d,%.3f,%.3f,%.3f", t, e.values[0], e.values[1], e.values[2]));
    }

    @Override public void onAccuracyChanged(Sensor s, int accuracy) { }

    void line(BufferedWriter w, String s) {
        try { w.write(s); w.newLine(); } catch (IOException ignored) { }
    }

    public synchronized void flush() {
        try { tx.flush(); gps.flush(); acc.flush(); } catch (IOException ignored) { }
    }

    public void close() {
        sensors.unregisterListener(this);
        location.removeUpdates(this);
        synchronized (this) {
            try { tx.close(); gps.close(); acc.close(); } catch (IOException ignored) { }
        }
    }
}
