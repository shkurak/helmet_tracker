package systems.vidar.hackrftx;

import android.hardware.usb.UsbConstants;
import android.hardware.usb.UsbDevice;
import android.hardware.usb.UsbDeviceConnection;
import android.hardware.usb.UsbEndpoint;
import android.hardware.usb.UsbInterface;
import android.hardware.usb.UsbManager;
import android.hardware.usb.UsbRequest;

import java.io.IOException;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;

/**
 * HackRF One as a transmitter over Android USB host, speaking the libhackrf vendor requests directly. It streams a
 * Signal (CW or Mavic-like bursts) in a loop. The bias tee is always off; the RF amp is off unless asked for, and
 * stopping or closing turns it off.
 */
public class HackRF implements AutoCloseable {
    public static final int VID = 0x1d50, PID = 0x6089;

    // libhackrf vendor requests
    static final int SET_TRANSCEIVER_MODE = 1, SAMPLE_RATE_SET = 6, BASEBAND_FILTER_BANDWIDTH_SET = 7,
            BOARD_ID_READ = 14, VERSION_STRING_READ = 15, SET_FREQ = 16, AMP_ENABLE = 17, SET_TXVGA_GAIN = 21,
            ANTENNA_ENABLE = 23;
    static final int MODE_OFF = 0, MODE_TX = 2;
    static final int OUT = UsbConstants.USB_DIR_OUT | UsbConstants.USB_TYPE_VENDOR;
    static final int IN = UsbConstants.USB_DIR_IN | UsbConstants.USB_TYPE_VENDOR;
    static final int N_REQUESTS = 16, BUF_SIZE = 128 * 1024;  // 2 MiB in flight: 52 ms at 40 MB/s (20 Msps)

    final UsbDeviceConnection conn;
    final UsbInterface intf;
    final UsbEndpoint out;
    Signal signal;
    int patternPos;
    Thread streamer;
    volatile boolean streaming;
    public final AtomicLong bytesSent = new AtomicLong();
    public volatile String streamError;

    public HackRF(UsbManager usb, UsbDevice d) throws IOException {
        conn = usb.openDevice(d);
        if (conn == null) throw new IOException("openDevice failed");
        intf = d.getInterface(0);
        if (!conn.claimInterface(intf, true)) { conn.close(); throw new IOException("claimInterface failed"); }
        UsbEndpoint ep = null;
        for (int i = 0; i < intf.getEndpointCount(); i++)
            if (intf.getEndpoint(i).getDirection() == UsbConstants.USB_DIR_OUT) ep = intf.getEndpoint(i);
        out = ep;
        if (out == null) { close(); throw new IOException("no bulk OUT endpoint"); }
        vendorOut(AMP_ENABLE, 0, 0, null, "amp off");
        vendorOut(ANTENNA_ENABLE, 0, 0, null, "bias tee off");
    }

    public int boardId() {
        byte[] b = new byte[1];
        return conn.controlTransfer(IN, BOARD_ID_READ, 0, 0, b, 1, 1000) == 1 ? b[0] : -1;
    }

    public String version() {
        byte[] b = new byte[255];
        int n = conn.controlTransfer(IN, VERSION_STRING_READ, 0, 0, b, b.length, 1000);
        return n > 0 ? new String(b, 0, n) : "?";
    }

    /** Signal centre to fHz; the LO goes to fHz - signal.offset. Works while streaming. */
    public void tune(long fHz) throws IOException {
        long lo = fHz - signal.offset;
        vendorOut(SET_FREQ, 0, 0, le32((int) (lo / 1_000_000), (int) (lo % 1_000_000)), "set freq");
    }

    /** TX VGA 0-47 dB and the RF amp (~+10 dB at 5.8 GHz). Whichever goes down is changed first. */
    public void setLevel(int txgain, boolean amp) throws IOException {
        if (txgain < 0 || txgain > 47) throw new IllegalArgumentException("txgain 0-47");
        if (!amp) vendorOut(AMP_ENABLE, 0, 0, null, "amp off");
        byte[] b = new byte[1];
        if (conn.controlTransfer(IN, SET_TXVGA_GAIN, 0, txgain, b, 1, 1000) != 1 || b[0] == 0)
            throw new IOException("txvga gain " + txgain + " rejected");
        if (amp) vendorOut(AMP_ENABLE, 1, 0, null, "amp on");
    }

    public void startTx(Signal s, long fHz) throws IOException {
        if (streaming) return;
        signal = s;
        patternPos = 0;
        vendorOut(SAMPLE_RATE_SET, 0, 0, le32(s.rate, 1), "sample rate");  // freq_hz, divider
        vendorOut(BASEBAND_FILTER_BANDWIDTH_SET, s.filterBw & 0xffff, s.filterBw >>> 16, null, "baseband filter");
        tune(fHz);
        vendorOut(SET_TRANSCEIVER_MODE, MODE_TX, 0, null, "TX mode");
        streaming = true;
        streamError = null;
        streamer = new Thread(this::stream, "hackrf-tx");
        streamer.start();
    }

    public void stopTx() {
        if (!streaming) return;
        streaming = false;
        conn.controlTransfer(OUT, AMP_ENABLE, 0, 0, null, 0, 1000);
        conn.controlTransfer(OUT, SET_TRANSCEIVER_MODE, MODE_OFF, 0, null, 0, 1000);
        try { streamer.join(2000); } catch (InterruptedException ignored) { }
    }

    public boolean isStreaming() { return streaming; }

    void stream() {
        List<UsbRequest> reqs = new ArrayList<>();
        Set<UsbRequest> pending = new HashSet<>();  // queued and not yet returned by requestWait
        try {
            for (int i = 0; i < N_REQUESTS; i++) {
                ByteBuffer buf = ByteBuffer.allocateDirect(BUF_SIZE);
                fill(buf);
                UsbRequest r = new UsbRequest();
                if (!r.initialize(conn, out)) throw new IOException("UsbRequest init failed");
                r.setClientData(buf);
                reqs.add(r);
                if (!r.queue(buf)) throw new IOException("queue failed");
                pending.add(r);
            }
            while (streaming) {
                UsbRequest r = conn.requestWait(1000);  // TimeoutException if the HackRF stops taking data
                if (r == null) throw new IOException("requestWait failed");
                pending.remove(r);
                ByteBuffer buf = (ByteBuffer) r.getClientData();
                bytesSent.addAndGet(buf.position());
                fill(buf);
                if (!streaming) break;
                if (!r.queue(buf)) throw new IOException("requeue failed");
                pending.add(r);
            }
        } catch (Exception e) {
            if (streaming) streamError = e.toString();
            streaming = false;
        } finally {
            // cancel() is asynchronous: a cancelled request still comes back through requestWait, and if it was
            // closed by then, the next stream's requestWait touches the freed request and the app dies (SIGSEGV).
            for (UsbRequest r : pending) r.cancel();
            while (!pending.isEmpty()) {
                try {
                    UsbRequest r = conn.requestWait(500);
                    if (r == null) break;
                    pending.remove(r);
                } catch (Exception e) {
                    break;
                }
            }
            for (UsbRequest r : reqs) if (!pending.contains(r)) r.close();  // never reaped: leak rather than crash
        }
    }

    /** Next BUF_SIZE bytes of the looped signal, so consecutive buffers continue it without a seam. */
    void fill(ByteBuffer buf) {
        byte[] p = signal.iq;
        buf.clear();
        while (buf.hasRemaining()) {
            int n = Math.min(buf.remaining(), p.length - patternPos);
            buf.put(p, patternPos, n);
            patternPos = (patternPos + n) % p.length;
        }
        buf.flip();
    }

    static byte[] le32(int a, int b) {
        return ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN).putInt(a).putInt(b).array();
    }

    void vendorOut(int req, int value, int index, byte[] data, String what) throws IOException {
        int len = data == null ? 0 : data.length;
        if (conn.controlTransfer(OUT, req, value, index, data, len, 1000) < 0) throw new IOException(what + " failed");
    }

    @Override public void close() {
        stopTx();
        conn.controlTransfer(OUT, AMP_ENABLE, 0, 0, null, 0, 1000);
        conn.releaseInterface(intf);
        conn.close();
    }
}
