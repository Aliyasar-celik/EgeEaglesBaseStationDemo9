package org.example.demo9;


import com.fazecast.jSerialComm.SerialPort;
import com.fazecast.jSerialComm.SerialPortEvent;
import com.fazecast.jSerialComm.SerialPortMessageListener;
import javafx.application.Application;
import javafx.application.Platform;
import javafx.geometry.Insets;
import javafx.geometry.Pos;
import javafx.scene.Node;
import javafx.scene.Scene;
import javafx.scene.chart.LineChart;
import javafx.scene.chart.NumberAxis;
import javafx.scene.chart.XYChart;
import javafx.scene.control.*;
import javafx.scene.layout.*;
import javafx.stage.Stage;

import java.nio.charset.StandardCharsets;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import com.fazecast.jSerialComm.SerialPort;
import java.util.Arrays;
import java.util.concurrent.*;
import java.util.*;
import java.util.concurrent.ConcurrentLinkedQueue;

public class MainApp extends Application {

    // ===== Types =====
    enum PacketType { OZGUN, TICARI, GY, MKU }
    enum SixFieldMode { AUTO, TICARI, MKU }

    interface Packet { PacketType type(); int packetNo(); }

    // --- HYI state aggregator (thread-safe through volatile + simple replaces) ---
    static final class HyiState {
        // Fixed choices you gave me
        static final int TEAM_ID = 35;
        static final double G_PER_MS2 = 1.0 / 9.80665;

        // Baseline for ramp-zeroed baro altitude
        volatile boolean rampZeroSet = false;
        volatile double rampZero = 0.0;

        // Last-known values (NaN means "not yet")
        volatile double baroAlt = Double.NaN;              // Özgün BMP_IRTIFA (meters)
        // Özgün rocket GPS
        volatile double ozLat = Double.NaN, ozLon = Double.NaN, ozGpsAlt = Double.NaN;
        // Ticari rocket GPS (fallback)
        volatile double tcLat = Double.NaN, tcLon = Double.NaN, tcGpsAlt = Double.NaN;
        // Payload (GY)
        volatile double gyLat = Double.NaN, gyLon = Double.NaN, gyGpsAlt = Double.NaN;

        // Dynamics
        volatile double gx = Double.NaN, gy = Double.NaN, gz = Double.NaN; // gyro (dps)
        volatile double ax = Double.NaN, ay = Double.NaN, az = Double.NaN; // accel (m/s^2)
        volatile double angle = Double.NaN;                                 // 0..180°
        volatile boolean k1 = false, k2 = false;

        // Derived getters used by packet builder
        double rocketLat() { return !Double.isNaN(ozLat) ? ozLat : (!Double.isNaN(tcLat) ? tcLat : 0.0); }
        double rocketLon() { return !Double.isNaN(ozLon) ? ozLon : (!Double.isNaN(tcLon) ? tcLon : 0.0); }
        double rocketGpsAlt() { return !Double.isNaN(ozGpsAlt) ? ozGpsAlt : (!Double.isNaN(tcGpsAlt) ? tcGpsAlt : 0.0); }
        double payloadLat() { return !Double.isNaN(gyLat) ? gyLat : 0.0; }
        double payloadLon() { return !Double.isNaN(gyLon) ? gyLon : 0.0; }
        double payloadGpsAlt() { return !Double.isNaN(gyGpsAlt) ? gyGpsAlt : 0.0; }

        // Ramp-zeroed baro altitude
        double baroZeroed() {
            double a = Double.isNaN(baroAlt) ? 0.0 : baroAlt;
            return rampZeroSet ? (a - rampZero) : a;
        }

        // Spec's "Durum" (1..4) from parachute triggers
        int durum() {
            if (k1 && k2) return 4;
            if (k1 && !k2) return 2;
            if (!k1 && k2) return 3;
            return 1;
        }
    }
    static final class HyiPacketBuilder {
        // 0-based indices (spec is 1-based)
        static final int IDX_TEAM     = 4;
        static final int IDX_COUNTER  = 5;
        static final int IDX_BARO     = 6;   // 6..9
        static final int IDX_R_GPSALT = 10;  // 10..13
        static final int IDX_R_LAT    = 14;  // 14..17
        static final int IDX_R_LON    = 18;  // 18..21
        static final int IDX_P_GPSALT = 22;  // 22..25
        static final int IDX_P_LAT    = 26;  // 26..29
        static final int IDX_P_LON    = 30;  // 30..33
        static final int IDX_S_GPSALT = 34;  // 34..37 (Zorlu → 0)
        static final int IDX_S_LAT    = 38;  // 38..41
        static final int IDX_S_LON    = 42;  // 42..45
        static final int IDX_GX       = 46;  // 46..49
        static final int IDX_GY       = 50;  // 50..53
        static final int IDX_GZ       = 54;  // 54..57
        static final int IDX_AX       = 58;  // 58..61 (g)
        static final int IDX_AY       = 62;  // 62..65 (g)
        static final int IDX_AZ       = 66;  // 66..69 (g)
        static final int IDX_ANGLE    = 70;  // 70..73
        static final int IDX_DURUM    = 74;  // 74
        static final int IDX_CRC      = 75;  // 75
        static final int IDX_CR       = 76;  // 0x0D
        static final int IDX_LF       = 77;  // 0x0A

        static byte[] build(HyiState s, int counter) {
            ByteBuffer bb = ByteBuffer.allocate(78).order(ByteOrder.LITTLE_ENDIAN);
            // Header
            bb.put(0, (byte)0xFF); bb.put(1, (byte)0xFF); bb.put(2, (byte)0x54); bb.put(3, (byte)0x52); // "TR"

            // Team & counter
            bb.put(IDX_TEAM, (byte)(HyiState.TEAM_ID & 0xFF));   // Byte 5 (1-based)
            bb.put(IDX_COUNTER, (byte)(counter & 0xFF));         // Byte 6

            // Floats (LE) — clamp to valid ranges where applicable
            putFloat(bb, IDX_BARO,     (float)s.baroZeroed());
            putFloat(bb, IDX_R_GPSALT, (float)s.rocketGpsAlt());
            putFloat(bb, IDX_R_LAT,    (float)clamp(s.rocketLat(), -90, 90));
            putFloat(bb, IDX_R_LON,    (float)clamp(s.rocketLon(), -180, 180));
            putFloat(bb, IDX_P_GPSALT, (float)s.payloadGpsAlt());
            putFloat(bb, IDX_P_LAT,    (float)clamp(s.payloadLat(), -90, 90));
            putFloat(bb, IDX_P_LON,    (float)clamp(s.payloadLon(), -180, 180));

            // Stage fields left as zero (Zorlu disabled)
            putFloat(bb, IDX_S_GPSALT, 0f);
            putFloat(bb, IDX_S_LAT,    0f);
            putFloat(bb, IDX_S_LON,    0f);

            // Gyro (dps)
            putFloat(bb, IDX_GX, (float)nz(s.gx));
            putFloat(bb, IDX_GY, (float)nz(s.gy));
            putFloat(bb, IDX_GZ, (float)nz(s.gz));

            // Accel in g (convert m/s² → g)
            putFloat(bb, IDX_AX, (float)(nz(s.ax) * HyiState.G_PER_MS2));
            putFloat(bb, IDX_AY, (float)(nz(s.ay) * HyiState.G_PER_MS2));
            putFloat(bb, IDX_AZ, (float)(nz(s.az) * HyiState.G_PER_MS2));

            // Angle 0..180°
            putFloat(bb, IDX_ANGLE, (float)clamp(nz(s.angle), 0, 180));

            // Durum 1..4
            bb.put(IDX_DURUM, (byte)(s.durum() & 0xFF));

            // CRC over bytes 4..74 inclusive (spec: Byte 5..Byte 75)
            int sum = 0;
            for (int i = 4; i <= 74; i++) sum += (bb.get(i) & 0xFF);
            bb.put(IDX_CRC, (byte)(sum % 256));

            // Trailer
            bb.put(IDX_CR, (byte)0x0D);
            bb.put(IDX_LF, (byte)0x0A);

            return bb.array();
        }

        private static void putFloat(ByteBuffer bb, int index, float v) {
            if (Float.isNaN(v) || Float.isInfinite(v)) v = 0f;
            bb.putFloat(index, v);
        }
        private static double clamp(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
        private static double nz(double v) { return Double.isNaN(v) || Double.isInfinite(v) ? 0.0 : v; }
    }
    static final class HyiTransmitterService {
        private final HyiState state;
        private SerialPort port;
        private ScheduledExecutorService exec;
        private volatile int counter = 0;

        // Debug last-packet hex halves (bind these to UI labels if you like)
        volatile String giden1Hex = "";
        volatile String giden2Hex = "";

        boolean isConnected() { return port != null && port.isOpen(); }
        void sendOnce() { txOnce(); }  // expose one-shot send for testing

        HyiTransmitterService(HyiState state) { this.state = state; }

        boolean connect(SerialPort selected) {
            disconnect();
            port = selected;
            if (port == null) return false;
            port.setComPortParameters(19200, 8, SerialPort.ONE_STOP_BIT, SerialPort.NO_PARITY);
            port.setComPortTimeouts(SerialPort.TIMEOUT_NONBLOCKING, 0, 0);
            if (!port.openPort()) return false; // open for writing
            exec = Executors.newSingleThreadScheduledExecutor(r -> {
                Thread t = new Thread(r, "HYI-TX"); t.setDaemon(true); return t;
            });
            exec.scheduleAtFixedRate(this::txOnce, 0, 100, TimeUnit.MILLISECONDS); // 10 Hz
            return true;
        }

        void disconnect() {
            if (exec != null) { exec.shutdownNow(); exec = null; }
            if (port != null && port.isOpen()) { port.closePort(); }
            port = null;
        }

        void setRampToCurrentBaro() {
            double baro = state.baroAlt;
            if (!Double.isNaN(baro)) { state.rampZero = baro; state.rampZeroSet = true; }
        }

        private void txOnce() {
            try {
                if (port == null || !port.isOpen()) return;
                byte[] pkt = HyiPacketBuilder.build(state, counter & 0xFF);
                counter = (counter + 1) & 0xFF;
                int wrote = port.writeBytes(pkt, pkt.length); // writes atomically
                if (wrote == pkt.length) {
                    // Update debug hex (first 39, last 39)
                    String hex = toHex(pkt);
                    giden1Hex = toHex(Arrays.copyOfRange(pkt, 0, 39));
                    giden2Hex = toHex(Arrays.copyOfRange(pkt, 39, 78));
                }
            } catch (Exception e) {
                // swallow or log; you can surface to UI if needed
            }
        }

        private static String toHex(byte[] b) {
            StringBuilder sb = new StringBuilder(b.length * 3);
            for (byte x : b) sb.append(String.format("0x%02X ", x));
            return sb.toString().trim();
        }
    }
    // (A) add fields on your MainApp
    private final HyiState hyiState = new HyiState();
    private final HyiTransmitterService hyiTx = new HyiTransmitterService(hyiState);
    private final javafx.scene.control.ComboBox<SerialPort> hyiPort = new javafx.scene.control.ComboBox<>();
    private final javafx.scene.control.Label giden1Lbl = new javafx.scene.control.Label();
    private final javafx.scene.control.Label giden2Lbl = new javafx.scene.control.Label();

    private HBox buildHyiToolbar() {
        ComboBox<String> hyiPortBox = new ComboBox<>();
        Button refresh = new Button("↻");
        Button connect = new Button("HYİ Connect");
        Button sendOnce = new Button("Send Once");
        Button setRamp = new Button("Set Ramp Altitude");

        Runnable refreshPorts = () -> {
            hyiPortBox.getItems().setAll(
                    Arrays.stream(SerialPort.getCommPorts()).map(SerialPort::getSystemPortName).toList()
            );
            if (!hyiPortBox.getItems().isEmpty()) hyiPortBox.getSelectionModel().select(0);
        };
        refresh.setOnAction(e -> refreshPorts.run());
        refreshPorts.run(); // initial fill

        connect.setOnAction(e -> {
            if (!hyiTx.isConnected()) {
                String name = hyiPortBox.getValue();
                if (name != null && !name.isBlank()) {
                    boolean ok = hyiTx.connect(SerialPort.getCommPort(name));
                    if (ok) connect.setText("HYİ Disconnect");
                }
            } else {
                hyiTx.disconnect();
                connect.setText("HYİ Connect");
            }
        });

        sendOnce.setOnAction(e -> hyiTx.sendOnce());
        setRamp.setOnAction(e -> hyiTx.setRampToCurrentBaro());

        HBox bar = new HBox(6, new Label("HYİ:"), hyiPortBox, refresh, connect, sendOnce, setRamp);
        bar.setAlignment(Pos.CENTER_LEFT);
        return bar;
    }
    private Node buildHyiPanel() {
        // populate ports list (call again when you need to refresh)
        hyiPort.getItems().setAll(SerialPort.getCommPorts());

        var connectBtn = new javafx.scene.control.Button("HYİ Connect");
        connectBtn.setOnAction(e -> {
            SerialPort sel = hyiPort.getValue();
            boolean ok = hyiTx.connect(sel);
            connectBtn.setText(ok ? "HYİ Disconnect" : "HYİ Connect");
            if (!ok) hyiTx.disconnect();
            connectBtn.setOnAction(ev -> { hyiTx.disconnect(); connectBtn.setText("HYİ Connect"); });
        });

        var refreshBtn = new javafx.scene.control.Button("Refresh Ports");
        refreshBtn.setOnAction(e -> hyiPort.getItems().setAll(SerialPort.getCommPorts()));

        var setRampBtn = new javafx.scene.control.Button("Set Ramp Altitude");
        setRampBtn.setOnAction(e -> hyiTx.setRampToCurrentBaro());

        // small timer to mirror last hex to labels
        var timer = new java.util.Timer(true);
        timer.scheduleAtFixedRate(new java.util.TimerTask() {
            @Override public void run() {
                Platform.runLater(() -> {
                    giden1Lbl.setText("GIDEN 1: " + hyiTx.giden1Hex);
                    giden2Lbl.setText("GIDEN 2: " + hyiTx.giden2Hex);
                });
            }
        }, 0, 250);

        var box = new javafx.scene.layout.VBox(4,
                new javafx.scene.control.Label("HYİ Port:"), hyiPort,
                new javafx.scene.layout.HBox(6, connectBtn, refreshBtn, setRampBtn),
                giden1Lbl, giden2Lbl
        );
        return box;
    }


    // ---- Packets
    static final class OzgunPacket implements Packet {
        final int packetNo; final double lat, lon, hdop, gpsAlt, bmpAlt;
        final double ax, ay, az, gx, gy, gz, zAngle; final boolean k1, k2; final int checksum;
        OzgunPacket(int p,double la,double lo,double hd,double gps,double bmp,
                    double ax,double ay,double az,double gx,double gy,double gz,double z,
                    boolean k1, boolean k2, int cs) {
            this.packetNo=p; this.lat=la; this.lon=lo; this.hdop=hd; this.gpsAlt=gps; this.bmpAlt=bmp;
            this.ax=ax; this.ay=ay; this.az=az; this.gx=gx; this.gy=gy; this.gz=gz; this.zAngle=z; this.k1=k1; this.k2=k2; this.checksum=cs;
        }
        public PacketType type(){ return PacketType.OZGUN; }
        public int packetNo(){ return packetNo; }
    }
    static final class TicariPacket implements Packet {
        final int packetNo; final double lat, lon, hdop, gpsAlt; final int checksum;
        TicariPacket(int p,double la,double lo,double hd,double gps,int cs) {
            this.packetNo=p; this.lat=la; this.lon=lo; this.hdop=hd; this.gpsAlt=gps; this.checksum=cs;
        }
        public PacketType type(){ return PacketType.TICARI; }
        public int packetNo(){ return packetNo; }
    }
    static final class GyPacket implements Packet {
        final int packetNo; final double lat, lon, hdop, gpsAlt, bmpAlt, bmpTemp; final int checksum;
        GyPacket(int p,double la,double lo,double hd,double gps,double bmp,double t,int cs) {
            this.packetNo=p; this.lat=la; this.lon=lo; this.hdop=hd; this.gpsAlt=gps; this.bmpAlt=bmp; this.bmpTemp=t; this.checksum=cs;
        }
        public PacketType type(){ return PacketType.GY; }
        public int packetNo(){ return packetNo; }
    }
    static final class MkuPacket implements Packet {
        final int packetNo; final double motorPress, tankPress, tankBottomTemp, motorBackTemp; final int checksum;
        MkuPacket(int p,double mp,double tp,double tbt,double mbt,int cs){
            this.packetNo=p; this.motorPress=mp; this.tankPress=tp; this.tankBottomTemp=tbt; this.motorBackTemp=mbt; this.checksum=cs;
        }
        public PacketType type(){ return PacketType.MKU; }
        public int packetNo(){ return packetNo; }
    }

    // ===== Parser (by field count, with safe 6-field heuristic)
    static final class PacketDetector {
        private SixFieldMode sixMode = SixFieldMode.AUTO;
        void setSixFieldMode(SixFieldMode mode){ this.sixMode = mode; }

        Optional<Packet> parse(String raw) {
            if (raw == null) return Optional.empty();
            String line = raw.trim();
            if (line.isEmpty()) return Optional.empty();
            String[] t = line.split(",");
            try {
                switch (t.length) {
                    case 16: // Özgün
                        return Optional.of(new OzgunPacket(
                                I(t[0]), D(t[1]), D(t[2]), D(t[3]), D(t[4]), D(t[5]),
                                D(t[6]), D(t[7]), D(t[8]), D(t[9]), D(t[10]), D(t[11]),
                                D(t[12]), B(t[13]), B(t[14]), I(t[15])
                        ));
                    case 8:  // GY
                        return Optional.of(new GyPacket(
                                I(t[0]), D(t[1]), D(t[2]), D(t[3]), D(t[4]), D(t[5]), D(t[6]), I(t[7])
                        ));
                    case 6: { // Ticari vs MKÜ
                        if (sixMode == SixFieldMode.TICARI)
                            return Optional.of(new TicariPacket(I(t[0]), D(t[1]), D(t[2]), D(t[3]), D(t[4]), I(t[5])));
                        if (sixMode == SixFieldMode.MKU)
                            return Optional.of(new MkuPacket(I(t[0]), D(t[1]), D(t[2]), D(t[3]), D(t[4]), I(t[5])));
                        double f1=D(t[1]), f2=D(t[2]), f3=D(t[3]);
                        boolean latLon = f1>=-90 && f1<=90 && f2>=-180 && f2<=180;
                        boolean hdopLikely = f3>=0 && f3<=20; // avoid classifying temps as HDOP
                        if (latLon && hdopLikely)
                            return Optional.of(new TicariPacket(I(t[0]), f1, f2, f3, D(t[4]), I(t[5])));
                        return Optional.of(new MkuPacket(I(t[0]), f1, f2, f3, D(t[4]), I(t[5])));
                    }
                    default:
                        return Optional.empty();
                }
            } catch (Exception ignore) {
                return Optional.empty();
            }
        }
        private static int I(String s){ return Integer.parseInt(s.trim()); }
        private static double D(String s){ return Double.parseDouble(s.trim()); }
        private static boolean B(String s){ return !"0".equals(s.trim()); }
    }

    // ===== Serial (line framing + event-based listener)
    static final class SerialService {
        private SerialPort port;
        private SerialPortMessageListener listener;
        private final StringBuilder buf = new StringBuilder();

        List<String> listPorts(){
            List<String> names = new ArrayList<>();
            for (SerialPort p : SerialPort.getCommPorts()) names.add(p.getSystemPortName());
            return names;
        }
        boolean isOpen(){ return port != null && port.isOpen(); }

        boolean open(String name, java.util.function.Consumer<String> onLine){
            close();
            port = SerialPort.getCommPort(name);
            port.setComPortParameters(115200, 8, SerialPort.ONE_STOP_BIT, SerialPort.NO_PARITY); // 115200 8N1
            port.setComPortTimeouts(SerialPort.TIMEOUT_NONBLOCKING, 0, 0);
            if (!port.openPort()) return false;

            // Use delimiter callback; still defensively frame in case multiple lines come together.
            listener = new SerialPortMessageListener() {
                @Override public int getListeningEvents() { return SerialPort.LISTENING_EVENT_DATA_RECEIVED; }
                @Override public byte[] getMessageDelimiter() { return new byte[]{ '\n' }; }
                @Override public boolean delimiterIndicatesEndOfMessage() { return true; }
                @Override public void serialEvent(SerialPortEvent event) {
                    String chunk = new String(event.getReceivedData(), StandardCharsets.UTF_8);
                    synchronized (buf) {
                        buf.append(chunk);
                        int idx;
                        // Handle both \r\n and \n
                        while ((idx = indexOfLineEnd(buf)) >= 0) {
                            String line = buf.substring(0, idx).replace("\r", "");
                            buf.delete(0, skipLineEnd(buf, idx));
                            if (!line.isBlank()) onLine.accept(line);
                        }
                    }
                }
            };
            port.addDataListener(listener);
            return true;
        }

        private static int indexOfLineEnd(StringBuilder sb){
            for (int i=0;i<sb.length();i++) {
                char c = sb.charAt(i);
                if (c=='\n') return i;
            }
            return -1;
        }
        private static int skipLineEnd(StringBuilder sb, int idx){
            // skip '\n' and any preceding '\r'
            if (idx>0 && sb.charAt(idx-1)=='\r') return idx+1;
            return idx+1;
        }
        void close(){
            if (port != null) {
                try {
                    if (listener != null) port.removeDataListener();
                    if (port.isOpen()) port.closePort();
                } catch (Exception ignore) {}
            }
            port=null; listener=null; buf.setLength(0);
        }
    }

    // ===== Charts (distinct series per type; nothing shared)
    static final class ChartRegistry {
        // Özgün (3 charts)
        final XYChart.Series<Number,Number> ozGpsAlt = named("GPS_IRTIFA");
        final XYChart.Series<Number,Number> ozBmpAlt = named("BMP_IRTIFA");
        final LineChart<Number,Number> ozAltChart = chart("Özgün: Altitude (m)", ozGpsAlt, ozBmpAlt);

        final XYChart.Series<Number,Number> ozAx = named("IVME_X");
        final XYChart.Series<Number,Number> ozAy = named("IVME_Y");
        final XYChart.Series<Number,Number> ozAz = named("IVME_Z");
        final LineChart<Number,Number> ozAccelChart = chart("Özgün: Accel (m/s²)", ozAx, ozAy, ozAz);

        final XYChart.Series<Number,Number> ozGx = named("GYRO_X");
        final XYChart.Series<Number,Number> ozGy = named("GYRO_Y");
        final XYChart.Series<Number,Number> ozGz = named("GYRO_Z");
        final LineChart<Number,Number> ozGyroChart = chart("Özgün: Gyro (deg/s)", ozGx, ozGy, ozGz);

        // GY (2 charts)
        final XYChart.Series<Number,Number> gyGpsAlt = named("GPS_IRTIFA");
        final XYChart.Series<Number,Number> gyBmpAlt = named("BMP_IRTIFA");
        final LineChart<Number,Number> gyAltChart = chart("GY: Altitude (m)", gyGpsAlt, gyBmpAlt);

        final XYChart.Series<Number,Number> gyBmpTemp = named("BMP_SICAKLIK");
        final LineChart<Number,Number> gyTempChart = chart("GY: Temperature (°C)", gyBmpTemp);

        // MKÜ (3 charts)
        final XYChart.Series<Number,Number> mkuMotorPress = named("MOTOR_BASINC");
        final LineChart<Number,Number> mkuMotorPressChart = chart("MKÜ: Motor Pressure", mkuMotorPress);

        final XYChart.Series<Number,Number> mkuTankPress = named("TANK_BASINC");
        final LineChart<Number,Number> mkuTankPressChart = chart("MKÜ: Tank Pressure", mkuTankPress);

        final XYChart.Series<Number,Number> mkuTankBtmTemp = named("TANK_ALTI_SICAKLIK");
        final XYChart.Series<Number,Number> mkuBackTemp   = named("MOTOR_ARKASI_SICAKLIK");
        final LineChart<Number,Number> mkuTempsChart = chart("MKÜ: Temperatures (°C)", mkuTankBtmTemp, mkuBackTemp);

        static XYChart.Series<Number,Number> named(String n){ XYChart.Series<Number,Number> s=new XYChart.Series<>(); s.setName(n); return s; }

        static LineChart<Number,Number> chart(String title, XYChart.Series<Number,Number>... series){
            NumberAxis x = new NumberAxis(); x.setLabel("Time (s)");
            NumberAxis y = new NumberAxis();
            LineChart<Number,Number> lc = new LineChart<>(x,y);
            lc.setTitle(title);
            lc.setAnimated(false);      // performance
            lc.setCreateSymbols(false); // performance
            lc.getData().addAll(series);
            lc.setMinHeight(180); lc.setPrefHeight(220);
            return lc;
        }
        void clearAll(){
            for (LineChart<Number,Number> lc : List.of(
                    ozAltChart, ozAccelChart, ozGyroChart, gyAltChart, gyTempChart, mkuMotorPressChart, mkuTankPressChart, mkuTempsChart)) {
                lc.getData().forEach(s -> s.getData().clear());
            }
        }
        void clear(PacketType t){
            switch (t){
                case OZGUN -> { ozGpsAlt.getData().clear(); ozBmpAlt.getData().clear();
                    ozAx.getData().clear(); ozAy.getData().clear(); ozAz.getData().clear();
                    ozGx.getData().clear(); ozGy.getData().clear(); ozGz.getData().clear(); }
                case GY    -> { gyGpsAlt.getData().clear(); gyBmpAlt.getData().clear(); gyBmpTemp.getData().clear(); }
                case MKU   -> { mkuMotorPress.getData().clear(); mkuTankPress.getData().clear();
                    mkuTankBtmTemp.getData().clear(); mkuBackTemp.getData().clear(); }
                case TICARI -> { /* no charts for Ticari; only latest-values */ }
            }
        }
    }

    // ===== Latest-values view (shows all groups simultaneously)
    static final class LatestValuesView {
        final Label kurt1 = badge("KURTARMA1: OFF", false);
        final Label kurt2 = badge("KURTARMA2: OFF", false);

        final Map<String, Label> oz = box();
        final Map<String, Label> tc = box();
        final Map<String, Label> gy = box();
        final Map<String, Label> mk = box();

        final VBox root = new VBox(8);

        LatestValuesView() {
            root.setPadding(new Insets(8));

            HBox top = new HBox(12, kurt1, kurt2);
            top.setAlignment(Pos.CENTER_LEFT);

            TitledPane pOz = section("Özgün Aviyonik", oz,
                    "PAKETNO","ENLEM","BOYLAM","HDOP","GPS_IRTIFA","BMP_IRTIFA",
                    "IVME_X","IVME_Y","IVME_Z","GYRO_X","GYRO_Y","GYRO_Z","Z_EKSENI_ACI","CHECKSUM");
            TitledPane pTc = section("Ticari Aviyonik", tc,
                    "PAKETNO","ENLEM","BOYLAM","HDOP","GPS_IRTIFA","CHECKSUM");
            TitledPane pGy = section("Görev Yükü", gy,
                    "PAKETNO","ENLEM","BOYLAM","HDOP","GPS_IRTIFA","BMP_IRTIFA","BMP_SICAKLIK","CHECKSUM");
            TitledPane pMk = section("MKÜ", mk,
                    "PAKETNO","MOTOR_BASINC","TANK_BASINC","TANK_ALTI_SICAKLIK","MOTOR_ARKASI_SICAKLIK","CHECKSUM");

            root.getChildren().addAll(top, pOz, pTc, pGy, pMk);
        }

        static Map<String, Label> box(){ return new LinkedHashMap<>(); }

        static Label badge(String text, boolean on){
            Label l = new Label(text);
            l.setStyle(on ? onStyle() : offStyle());
            return l;
        }
        static String onStyle(){  return "-fx-font-weight:bold;-fx-padding:4 8;-fx-background-color:#dff5e1;-fx-border-color:#6ac56a;-fx-border-radius:4;-fx-background-radius:4;"; }
        static String offStyle(){ return "-fx-font-weight:bold;-fx-padding:4 8;-fx-background-color:#f5e1e1;-fx-border-color:#d36a6a;-fx-border-radius:4;-fx-background-radius:4;"; }

        static TitledPane section(String title, Map<String,Label> map, String... keys){
            GridPane g = new GridPane(); g.setHgap(8); g.setVgap(4); g.setPadding(new Insets(8));
            int r=0;
            for (String k : keys){
                Label lk = new Label(k + ":"); lk.setStyle("-fx-font-weight:bold;");
                Label lv = new Label("—"); map.put(k, lv);
                g.add(lk, 0, r); g.add(lv, 1, r); r++;
            }
            TitledPane tp = new TitledPane(title, g); tp.setExpanded(true); return tp;
        }
        static void set(Map<String,Label> m, String k, Object v){ Label L=m.get(k); if (L!=null) L.setText(String.valueOf(v)); }

        void clearAll(){
            for (Map<String,Label> m : List.of(oz, tc, gy, mk)) m.values().forEach(l -> l.setText("—"));
            kurt1.setText("KURTARMA1: OFF"); kurt1.setStyle(offStyle());
            kurt2.setText("KURTARMA2: OFF"); kurt2.setStyle(offStyle());
        }

        void update(OzgunPacket p){
            set(oz,"PAKETNO",p.packetNo);
            set(oz,"ENLEM",p.lat); set(oz,"BOYLAM",p.lon); set(oz,"HDOP",p.hdop);
            set(oz,"GPS_IRTIFA",p.gpsAlt); set(oz,"BMP_IRTIFA",p.bmpAlt);
            set(oz,"IVME_X",p.ax); set(oz,"IVME_Y",p.ay); set(oz,"IVME_Z",p.az);
            set(oz,"GYRO_X",p.gx); set(oz,"GYRO_Y",p.gy); set(oz,"GYRO_Z",p.gz);
            set(oz,"Z_EKSENI_ACI",p.zAngle); set(oz,"CHECKSUM",p.checksum);
            kurt1.setText("KURTARMA1: " + (p.k1? "ON":"OFF")); kurt1.setStyle(p.k1? onStyle():offStyle());
            kurt2.setText("KURTARMA2: " + (p.k2? "ON":"OFF")); kurt2.setStyle(p.k2? onStyle():offStyle());
        }
        void update(TicariPacket p){
            set(tc,"PAKETNO",p.packetNo);
            set(tc,"ENLEM",p.lat); set(tc,"BOYLAM",p.lon); set(tc,"HDOP",p.hdop);
            set(tc,"GPS_IRTIFA",p.gpsAlt); set(tc,"CHECKSUM",p.checksum);
        }
        void update(GyPacket p){
            set(gy,"PAKETNO",p.packetNo);
            set(gy,"ENLEM",p.lat); set(gy,"BOYLAM",p.lon); set(gy,"HDOP",p.hdop);
            set(gy,"GPS_IRTIFA",p.gpsAlt); set(gy,"BMP_IRTIFA",p.bmpAlt);
            set(gy,"BMP_SICAKLIK",p.bmpTemp); set(gy,"CHECKSUM",p.checksum);
        }
        void update(MkuPacket p){
            set(mk,"PAKETNO",p.packetNo);
            set(mk,"MOTOR_BASINC",p.motorPress); set(mk,"TANK_BASINC",p.tankPress);
            set(mk,"TANK_ALTI_SICAKLIK",p.tankBottomTemp); set(mk,"MOTOR_ARKASI_SICAKLIK",p.motorBackTemp);
            set(mk,"CHECKSUM",p.checksum);
        }
    }

    // ===== App state
    private final SerialService serial = new SerialService();
    private final PacketDetector detector = new PacketDetector();
    private final ChartRegistry charts = new ChartRegistry();
    private final LatestValuesView latest = new LatestValuesView();
    private final Map<PacketType,Integer> lastPkt = new EnumMap<>(PacketType.class);
    private final ConcurrentLinkedQueue<String> inbox = new ConcurrentLinkedQueue<>();
    private volatile long t0Nano = -1L; // set on first sample after connect/reset

    private double nowSeconds() {
        long n = System.nanoTime();
        if (t0Nano < 0) t0Nano = n;              // first sample defines t0
        return (n - t0Nano) / 1_000_000_000.0;   // elapsed seconds
    }

    // ===== UI
    @Override public void start(Stage stage) {
        // Top bar: port selection + connect + reset + 6-field mode + kurtarma
        ComboBox<String> portCombo = new ComboBox<>();
        portCombo.getItems().setAll(serial.listPorts());
        if (!portCombo.getItems().isEmpty()) portCombo.getSelectionModel().select(0);
        Button refreshBtn = new Button("Refresh");
        refreshBtn.setOnAction(e -> { portCombo.getItems().setAll(serial.listPorts()); if (!portCombo.getItems().isEmpty()) portCombo.getSelectionModel().select(0); });
        Button connectBtn = new Button("Connect");
        Label status = new Label("Disconnected"); status.setStyle("-fx-text-fill:#a00;-fx-font-weight:bold;");
        Button resetBtn = new Button("Reset");


        ComboBox<SixFieldMode> sixMode = new ComboBox<>();
        sixMode.getItems().addAll(SixFieldMode.AUTO, SixFieldMode.TICARI, SixFieldMode.MKU);
        sixMode.getSelectionModel().select(SixFieldMode.AUTO);
        sixMode.valueProperty().addListener((obs, o, n) -> detector.setSixFieldMode(n));

        Region spacer = new Region(); HBox.setHgrow(spacer, Priority.ALWAYS);
        HBox top = new HBox(10, new Label("Port:"), portCombo, refreshBtn, connectBtn, new Separator(),
                new Label("6-field:"), sixMode, new Separator(), resetBtn, new Separator(), new Label("Status:"), status,
                spacer, latest.kurt1, latest.kurt2);

        top.getChildren().addAll(new Separator(), buildHyiToolbar());

        top.setPadding(new Insets(8)); top.setAlignment(Pos.CENTER_LEFT);

        // Center (latest values)
        ScrollPane centerScroll = new ScrollPane(latest.root); centerScroll.setFitToWidth(true); centerScroll.setPrefWidth(520);

        // Left charts (Özgün)
        VBox leftCharts = new VBox(8, charts.ozAltChart, charts.ozAccelChart, charts.ozGyroChart); leftCharts.setPadding(new Insets(8));
        TitledPane leftPane = new TitledPane("Özgün Aviyonik (3 charts)", leftCharts); leftPane.setExpanded(true);

        // Right charts (GY + MKÜ)
        VBox gyBox  = new VBox(8, charts.gyAltChart, charts.gyTempChart); gyBox.setPadding(new Insets(8));
        TitledPane gyPane = new TitledPane("Görev Yükü (2 charts)", gyBox); gyPane.setExpanded(true);

        VBox mkuBox = new VBox(8, charts.mkuMotorPressChart, charts.mkuTankPressChart, charts.mkuTempsChart); mkuBox.setPadding(new Insets(8));
        TitledPane mkuPane = new TitledPane("MKÜ (3 charts)", mkuBox); mkuPane.setExpanded(true);

        VBox rightBox = new VBox(8, gyPane, mkuPane); rightBox.setPadding(new Insets(8));

        SplitPane split = new SplitPane(new ScrollPane(leftPane), centerScroll, new ScrollPane(rightBox));
        split.setDividerPositions(0.33, 0.66);

        BorderPane root = new BorderPane(); root.setTop(top); root.setCenter(split);

        Scene scene = new Scene(root, 1280, 800);
        stage.setTitle("Real-time Telemetry Dashboard");
        stage.setScene(scene);
        stage.show();

        // Buttons
        connectBtn.setOnAction(e -> {
            if (!serial.isOpen()) {
                String sel = portCombo.getSelectionModel().getSelectedItem();
                if (sel == null || sel.isBlank()) return;
                boolean ok = serial.open(sel, line -> inbox.add(line)); // queue lines
                if (ok) {
                    status.setText("Connected to " + sel); status.setStyle("-fx-text-fill:#0a0;-fx-font-weight:bold;");
                    connectBtn.setText("Disconnect");
                } else {
                    status.setText("Open failed"); status.setStyle("-fx-text-fill:#a00;-fx-font-weight:bold;");
                }
            } else {
                serial.close();
                status.setText("Disconnected"); status.setStyle("-fx-text-fill:#a00;-fx-font-weight:bold;");
                connectBtn.setText("Connect");
            }
        });
        resetBtn.setOnAction(e -> resetAll());

        // UI pump: drain serial queue and update ALL groups "at the same time"
        // (One runLater per batch to minimize contention)
        Timer t = new Timer("ui-pump", true);
        t.scheduleAtFixedRate(new java.util.TimerTask() {
            @Override public void run() {
                if (inbox.isEmpty()) return;
                List<String> batch = new ArrayList<>(256);
                String s; while ((s = inbox.poll()) != null && batch.size() < 512) batch.add(s);
                Platform.runLater(() -> {
                    for (String line : batch) detector.parse(line).ifPresent(MainApp.this::onPacketOnFx);
                });
            }
        }, 20, 20);
        stage.setOnCloseRequest(e -> { t.cancel(); serial.close(); });
    }

    private void onPacketOnFx(Packet p){
        // auto-clear on packet wrap (unchanged) ...
        Integer last = lastPkt.get(p.type());
        if (last != null && p.packetNo() < last) charts.clear(p.type());
        lastPkt.put(p.type(), p.packetNo());

        double t = nowSeconds(); // ← elapsed seconds since connect/reset

        switch (p.type()){
            case OZGUN -> {
                OzgunPacket z = (OzgunPacket)p;
                latest.update(z);
                charts.ozGpsAlt.getData().add(new XYChart.Data<>(t, z.gpsAlt));
                charts.ozBmpAlt.getData().add(new XYChart.Data<>(t, z.bmpAlt));
                charts.ozAx.getData().add(new XYChart.Data<>(t, z.ax));
                charts.ozAy.getData().add(new XYChart.Data<>(t, z.ay));
                charts.ozAz.getData().add(new XYChart.Data<>(t, z.az));
                charts.ozGx.getData().add(new XYChart.Data<>(t, z.gx));
                charts.ozGy.getData().add(new XYChart.Data<>(t, z.gy));
                charts.ozGz.getData().add(new XYChart.Data<>(t, z.gz));
                hyiState.baroAlt = z.bmpAlt;      // meters
                hyiState.ozLat   = z.lat;
                hyiState.ozLon   = z.lon;
                hyiState.ozGpsAlt = z.gpsAlt;
                hyiState.gx = z.gx; hyiState.gy = z.gy; hyiState.gz = z.gz;  // dps
                hyiState.ax = z.ax; hyiState.ay = z.ay; hyiState.az = z.az;  // m/s^2 (will be converted to g)
                hyiState.angle = z.zAngle;
                hyiState.k1 = z.k1; hyiState.k2 = z.k2;
            }
            case TICARI -> {
                TicariPacket tc = (TicariPacket)p;
                latest.update(tc);
                hyiState.tcLat = tc.lat; hyiState.tcLon = tc.lon; hyiState.tcGpsAlt = tc.gpsAlt;
                // (No Ticari charts by spec; add here if you decide to plot it too)
            }
            case GY -> {
                GyPacket g = (GyPacket)p;
                latest.update(g);
                charts.gyGpsAlt.getData().add(new XYChart.Data<>(t, g.gpsAlt));
                charts.gyBmpAlt.getData().add(new XYChart.Data<>(t, g.bmpAlt));
                charts.gyBmpTemp.getData().add(new XYChart.Data<>(t, g.bmpTemp));
                hyiState.gyLat = g.lat; hyiState.gyLon = g.lon; hyiState.gyGpsAlt = g.gpsAlt;
            }
            case MKU -> {
                MkuPacket m = (MkuPacket)p;
                latest.update(m);
                charts.mkuMotorPress.getData().add(new XYChart.Data<>(t, m.motorPress));
                charts.mkuTankPress.getData().add(new XYChart.Data<>(t, m.tankPress));
                charts.mkuTankBtmTemp.getData().add(new XYChart.Data<>(t, m.tankBottomTemp));
                charts.mkuBackTemp.getData().add(new XYChart.Data<>(t, m.motorBackTemp));
            }
        }
    }

    private void resetAll(){
        charts.clearAll(); latest.clearAll(); lastPkt.clear();
        t0Nano = -1L;
    }

    @Override public void stop(){ serial.close(); }

    public static void main(String[] args){ launch(args); }
}
