package org.firstinspires.ftc.teamcode.Biobuzz_subsystems;

import android.graphics.Bitmap;
import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.android.Utils;
import org.opencv.core.Mat;

/**
 * A crash-proof source for the Driver Station "Camera Stream" (and FTC Dashboard).
 *
 * WHY: by default EasyOpenCV (inside VisionPortal) serves the DS camera stream itself. For every
 * streamed frame it renders the image and runs every processor's onDrawFrame on the camera frame
 * thread, inside its "user code" guard. That code ONLY runs while the stream is open. If anything
 * in it throws, EasyOpenCV fires an emergency stop (OpModeManager.initOpMode("$Stop$Robot$")) from
 * that frame thread while still holding its frame lock. Stopping the opmode then runs EasyOpenCV's
 * own stop hook, closeCameraDevice(), which needs that same frame lock -> the stop never finishes
 * -> "OpMode stuck in stop()" and the Robot Controller restarts.
 *
 * This processor takes over the stream (call {@link #install()} AFTER the VisionPortal is built,
 * because EasyOpenCV registers itself while it is being built). It copies a frame to a Bitmap only
 * while someone is watching, never draws anything, and catches every Throwable, so watching the
 * stream can no longer stop the opmode.
 */
public class SafeCameraStream implements VisionProcessor, CameraStreamSource {
    /** Keep converting frames this long after the last frame request, NANOSECONDS. */
    private static final long WATCH_WINDOW_NS = 2_000_000_000L;

    private volatile Bitmap lastFrame = Bitmap.createBitmap(1, 1, Bitmap.Config.RGB_565);
    private volatile long lastRequestNanos = 0;

    /** Makes this the Driver Station camera stream source (replacing EasyOpenCV's). */
    public void install() {
        try {
            CameraStreamServer.getInstance().setSource(this);
        } catch (Throwable ignored) {
        }
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (System.nanoTime() - lastRequestNanos > WATCH_WINDOW_NS) return null;
        try {
            Bitmap b = Bitmap.createBitmap(frame.width(), frame.height(), Bitmap.Config.RGB_565);
            Utils.matToBitmap(frame, b);
            lastFrame = b;
        } catch (Throwable ignored) {
        }
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
    }

    @Override
    public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
        lastRequestNanos = System.nanoTime();
        final Bitmap b = lastFrame;
        try {
            continuation.dispatch(consumer -> consumer.accept(b));
        } catch (Throwable ignored) {
        }
    }
}
