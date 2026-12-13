package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;

import java.util.ArrayList;

@Config
public class Globals {
    public static long LOOP_START = System.nanoTime();
    public static double LOOP_TIME = 0.0;
    public static RunMode RUNMODE = RunMode.TESTER;
    public static boolean TESTING_DISABLE_CONTROL = true;
    public static boolean isRed = true;
    /** PhotonCore's unanswered motor/servo writes. Turn off (Dashboard, between OpModes) to test hub disconnects. */
    public static boolean USE_PHOTON = true;
    /** Send Expansion Hub / Servo Hub writes from a background thread (still one at a time, acked). Read at OpMode init. */
    public static boolean ASYNC_HUB_WRITES = false;
    /** Limelight ball tracking. Off until the Limelight is wired: OpModes that ask for vision then run without it. */
    public static boolean USE_VISION = false;
    public static boolean USE_ARDUCAM = false;
    public static long autoStartTime = -1;
    public static boolean autoHang = true;
    public static boolean gotBloodyAnnihilated = false;

    public static boolean fullField = false;
    public static double LLHeight = 10;
    public static double LlAngle = 20;
    public static double ballRadius = 2.5;
    public static double LLOffsetForward = 8.9;

    public static boolean DRIVETRAIN_ENABLED = true;
    public static double TRACK_WIDTH = 11.27;
    public static double ROBOT_WIDTH = 16.04;
    public static double ROBOT_LENGTH = 18.0;
    public static double ROBOT_BACK_LENGTH = 6.2;
    public static double ROBOT_FORWARD_LENGTH = 7.4;
    // Corner reset: measured, the red corner pose is (62.91, -59.47) and blue's is its mirror.
    public static double CENTER_TO_BACK = 72 - 59.47;
    public static double CENTER_TO_SIDE = 72 - 62.91;
    public static boolean RED_CORNER_PLUS_X = true;
    public static int BALL_PATTERN = 0;
    public static Pose2d ROBOT_POSITION = new Pose2d(0,0,0);
    public static Pose2d ROBOT_VELOCITY = new Pose2d(0,0,0);
    public static Pose2d ROBOT_GLOBAL_VELOCITY = new Pose2d(0,0,0);
    public static Pose2d ROBOT_GLOBAL_ACCELERATION = new Pose2d(0,0,0);
    public static Pose2d AUTO_ENDING_POSE = new Pose2d(0,0,0);

    public static void START_LOOP() {
        LOOP_START = System.nanoTime();
    }

    public static Pose2d redTag = new Pose2d(-58.3414795, 55.6424675);
    public static Pose2d blueTag = new Pose2d(-58.3414795, -55.6424675);
    public static double tagHeight = 29.5;

    public static double GET_LOOP_TIME() {
        LOOP_TIME = (System.nanoTime() - LOOP_START) / 1.0e9;
        return LOOP_TIME;
    }
}
