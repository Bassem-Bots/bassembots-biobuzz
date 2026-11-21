package org.firstinspires.ftc.teamcode.helpers;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.imgcodecs.Imgcodecs;
import org.opencv.imgproc.Imgproc;

/**
 * Measures how bright the camera picture is, so "the camera sees no tags" can be
 * told apart from "the picture is black". Looks at one frame in every 15 to stay cheap.
 */
public class BrightnessProbe implements VisionProcessor {

    private static final int EVERY_N_FRAMES = 15;

    private final MatOfDouble mean = new MatOfDouble();
    private final MatOfDouble spread = new MatOfDouble();
    private int countdown = 0;

    private volatile double brightness = -1;
    private volatile double contrast = -1;
    private volatile int width = 0;
    private volatile int height = 0;
    private volatile String error = null;
    private volatile double sharpness = -1;
    private volatile String snapshotPath = null;
    private volatile String snapshotStatus = "none yet";

    private final Mat grey = new Mat();
    private final Mat edges = new Mat();
    private final Mat bgr = new Mat();

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        saveSnapshotIfAsked(frame);

        if (countdown-- > 0) {
            return null;
        }
        countdown = EVERY_N_FRAMES - 1;

        // This runs on the camera's own thread. Nothing here may ever stop the camera,
        // so any failure is recorded and swallowed.
        try {
            Core.meanStdDev(frame, mean, spread);
            double[] m = mean.toArray();
            double[] s = spread.toArray();
            int channels = Math.min(3, m.length);
            double sumMean = 0;
            double sumSpread = 0;
            for (int i = 0; i < channels; i++) {
                sumMean += m[i];
                sumSpread += s[i];
            }
            brightness = sumMean / channels;
            contrast = sumSpread / channels;
            width = frame.cols();
            height = frame.rows();

            // Sharpness: how strong the edges in the picture are. A blurry
            // (out of focus) picture scores low.
            Imgproc.cvtColor(frame, grey, Imgproc.COLOR_RGBA2GRAY);
            Imgproc.Laplacian(grey, edges, org.opencv.core.CvType.CV_64F);
            Core.meanStdDev(edges, mean, spread);
            double sd = spread.toArray()[0];
            sharpness = sd * sd;
        } catch (Throwable t) {
            error = t.toString();
        }
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
    }

    /** Average picture brightness, 0 (black) to 255 (white). -1 until a frame arrives. */
    public double getBrightness() {
        return brightness;
    }

    /** How much the picture varies. Near 0 means a flat, featureless picture. */
    public double getContrast() {
        return contrast;
    }

    private void saveSnapshotIfAsked(Mat frame) {
        String path = snapshotPath;
        if (path == null) {
            return;
        }
        snapshotPath = null;
        try {
            Imgproc.cvtColor(frame, bgr, Imgproc.COLOR_RGBA2BGR);
            boolean ok = Imgcodecs.imwrite(path, bgr);
            snapshotStatus = ok ? "SAVED " + path : "FAILED to write " + path;
        } catch (Throwable t) {
            snapshotStatus = "FAILED: " + t;
        }
    }

    /** Saves the next camera picture to this file on the Control Hub. */
    public void requestSnapshot(String path) {
        snapshotStatus = "saving...";
        snapshotPath = path;
    }

    public String getSnapshotStatus() {
        return snapshotStatus;
    }

    /** Edge strength of the picture. Higher is sharper. -1 until a frame arrives. */
    public double getSharpness() {
        return sharpness;
    }

    /** Null unless measuring the picture failed. */
    public String getError() {
        return error;
    }

    public int getWidth() {
        return width;
    }

    public int getHeight() {
        return height;
    }
}
