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
 * HackRF One as a CW source over Android USB host, speaking the libhackrf vendor requests directly.
 * Same scheme as hackrf_cw.py: 2 Msps, the LO sits OFFSET below the requested frequency and the stream is a
 * complex tone at +OFFSET (amplitude 127), so the tone lands on the requested frequency and the LO leak stays
 * 250 kHz away. The bias tee is always off; the RF amp is off unless asked for, and close() turns it off.
 */
public class HackRF implements AutoCloseable {
    public static final int VID = 0x1d50, PID = 0x6089;
    public static final int RATE = 2_000_000, OFFSET = 250_000;

    // libhackrf vendor requests
    static final int SET_TRANSCEIVER_MODE = 1, SAMPLE_RATE_SET = 6, BASEBAND_FILTER_BANDWIDTH_SET = 7,
            BOARD_ID_READ = 14, VERSION_STRING_READ = 15, SET_FREQ = 16, AMP_ENABLE = 17, SET_TXVGA_GAIN = 21,
            ANTENNA_ENABLE = 23;
    static final int MODE_OFF = 0, MODE_TX = 2;
    static final int OUT = UsbConstants.USB_DIR_OUT | UsbConstants.USB_TYPE_VENDOR;
    static final int IN = UsbConstants.USB_DIR_IN | UsbConstants.USB_TYPE_VENDOR;
    static final int N_REQUESTS = 8, BUF_SIZE = 64 * 1024;  // 8 x 64 KiB in flight = 128 ms at 4 MB/s

    final UsbDeviceConnection conn;
    final UsbInterface intf;
    final UsbEndpoint out;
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
        vendorOut(SAMPLE_RATE_SET, 0, 0, le32(RATE, 1), "sample rate");  // freq_hz, divider
        int bw = 1_750_000;  // what libhackrf picks for 2 Msps (0.75 * rate, rounded up to a MAX2837 setting)
        vendorOut(BASEBAND_FILTER_BANDWIDTH_SET, bw & 0xffff, bw >>> 16, null, "baseband filter");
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

    /** Tone to fHz; the LO goes to fHz - OFFSET. Works while streaming. */
    public void tune(long fHz) throws IOException {
        long lo = fHz - OFFSET;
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

    public void startTx() throws IOException {
        if (streaming) return;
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
        byte[] cycle = toneCycle();
        List<UsbRequest> reqs = new ArrayList<>();
        Set<UsbRequest> pending = new HashSet<>();  // queued and not yet returned by requestWait
        try {
            for (int i = 0; i < N_REQUESTS; i++) {
                ByteBuffer buf = ByteBuffer.allocateDirect(BUF_SIZE);
                while (buf.hasRemaining()) buf.put(cycle);  // whole cycles, so there is no seam
                buf.flip();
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
                buf.rewind();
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

    static byte[] toneCycle() {
        int period = RATE / OFFSET;  // 8 samples
        byte[] iq = new byte[2 * period];
        for (int k = 0; k < period; k++) {
            double ph = 2 * Math.PI * k / period;
            iq[2 * k] = (byte) Math.round(127 * Math.cos(ph));
            iq[2 * k + 1] = (byte) Math.round(127 * Math.sin(ph));
        }
        return iq;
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
