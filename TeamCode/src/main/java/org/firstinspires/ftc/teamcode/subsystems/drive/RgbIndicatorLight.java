package org.firstinspires.ftc.teamcode.subsystems.drive;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Random;

/** PWM control for the goBILDA 3118-0808-0002 RGB Indicator Light. */
public final class RgbIndicatorLight {
    public static final String HARDWARE_NAME = "light1";
    private static final double MIN_PWM_US = 500;
    private static final double MAX_PWM_US = 2500;
    private static final double COLOR_INTERVAL_SECONDS = 1.0;

    // Pulse widths from goBILDA Product Insight #4. Values between colors are also valid.
    public enum Color {
        RED(1100), ORANGE(1200), YELLOW(1300), SAGE(1400), GREEN(1500),
        AZURE(1600), BLUE(1700), INDIGO(1800), VIOLET(1900), WHITE(2000);

        private final int pulseMicros;

        Color(int pulseMicros) {
            this.pulseMicros = pulseMicros;
        }
    }

    private static final Color[] COLORS = Color.values();
    private final ServoImplEx servo;
    private final ElapsedTime colorTimer = new ElapsedTime();
    private final Random random = new Random();
    private Color color;

    public RgbIndicatorLight(HardwareMap hardwareMap) {
        servo = hardwareMap.tryGet(ServoImplEx.class, HARDWARE_NAME);
        if (isConfigured()) {
            servo.setDirection(ServoImplEx.Direction.FORWARD);
            servo.setPwmRange(new PwmControl.PwmRange(MIN_PWM_US, MAX_PWM_US));
            off();
        }
    }

    public boolean isConfigured() {
        return servo != null;
    }

    public Color getColor() {
        return color;
    }

    public void setColor(Color color) {
        if (!isConfigured() || this.color == color) return;
        setPulseWidth(color.pulseMicros);
        this.color = color;
        colorTimer.reset();
    }

    public void off() {
        if (!isConfigured()) return;
        setPulseWidth(1000);
        color = null;
    }

    /** Call once per OpMode loop. Only sends a PWM update when the color changes. */
    public void cycleRandomColors() {
        if (!isConfigured()) return;
        if (color == null) {
            setColor(COLORS[random.nextInt(COLORS.length)]);
        } else if (colorTimer.seconds() >= COLOR_INTERVAL_SECONDS) {
            int offset = 1 + random.nextInt(COLORS.length - 1);
            setColor(COLORS[(color.ordinal() + offset) % COLORS.length]);
        }
    }

    private void setPulseWidth(double pulseMicros) {
        servo.setPosition((pulseMicros - MIN_PWM_US) / (MAX_PWM_US - MIN_PWM_US));
    }
}
