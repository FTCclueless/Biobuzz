package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Size;
import org.opencv.imgproc.CLAHE;
import org.opencv.imgproc.Imgproc;

/**
 * CLAHE (contrast-limited adaptive histogram equalization) on the camera frame, in place, before the
 * AprilTag processor sees it. The VisionPortal hands every processor the same Mat in the order they
 * were added, and the AprilTag processor turns it gray first thing, so we equalize the gray image and
 * write it back. The BIOBUZZ tags face down from under the hive cells: the camera looks up into the
 * arena lights at a tag in shadow, which is exactly the low-local-contrast case CLAHE fixes.
 *
 * The dashboard stream shows the equalized image, so tune CLIP / TILES by watching it.
 */
@Config
public class ClaheProcessor implements VisionProcessor {
    public static boolean ENABLED = true;
    /** Contrast cap per tile: 2-3 lifts shadowed tags; higher also lifts sensor noise (watch GAIN). */
    public static double CLIP = 2.5;
    /** Tiles per side. 8 at 640x480 = 80x60 px tiles, about one tag at 3-4 ft. */
    public static int TILES = 8;

    private final Mat gray = new Mat();
    private CLAHE clahe;
    private double builtClip = -1;
    private int builtTiles = -1;

    @Override
    public void init(int width, int height, CameraCalibration calibration) {}

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (!ENABLED) return null;
        if (clahe == null || CLIP != builtClip || TILES != builtTiles) { // live-tunable from the dashboard
            builtClip = CLIP;
            builtTiles = Math.max(1, TILES);
            clahe = Imgproc.createCLAHE(builtClip, new Size(builtTiles, builtTiles));
        }
        Imgproc.cvtColor(frame, gray, Imgproc.COLOR_RGBA2GRAY);
        clahe.apply(gray, gray);
        Imgproc.cvtColor(gray, frame, Imgproc.COLOR_GRAY2RGBA);
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {}
}
