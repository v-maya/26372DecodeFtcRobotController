package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.util.Timer;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Red Near Auto")
public class RNPedroPathingAuto extends OpMode {
    private Follower follower;
    private Timer pathTimer, opModeTimer;
    public enum PathState {
        // Start Position_End Position
        // Drive -> Movement state
        // Shoot -> Attempt to score the artifact
        DRIVE_STARTPOS_SHOOTPOS,
        SHOOT_PRELOAD,
        DRIVE_SHOOTPOS_PREPFIRSTROWPOS,
        DRIVE_PREPFIRSTPOS_GETFIRSTPOS,
        DRIVE_GETFIRSTPOS_SHOOTPOS,
    }

    PathState pathState;

    // Starting position facing TOWARDS the red goal
    private final Pose startPose = new Pose(123.18634423897582, 122.91322901849215, Math.toRadians(37));
    // Pose in order to shoot the artifacts into the goal
    private final Pose shootPose = new Pose(106.5945945945946, 104.82503556187764, Math.toRadians(50));
    // Moving in order to collect the first three artifacts in the first row
    private final Pose preparePose = new Pose (102.17780938833569, 83.84068278805121, Math.toRadians(0));
    // Actually gets the artifacts in the first row
    private final Pose fraPose = new Pose (127.524893314367, 83.69843527738264, Math.toRadians(0));
    private PathChain driveStartPosShootPos, driveShootPrepFirstPos, drivePrepGetFirstPos, driveGetFirstShootPos;

    public void buildPaths() {
        driveStartPosShootPos = follower.pathBuilder()
                .addPath(new BezierLine(startPose, shootPose))
                .setLinearHeadingInterpolation(startPose.getHeading(), shootPose.getHeading())
                .build();
        driveShootPrepFirstPos = follower.pathBuilder()
                .addPath(new BezierLine(shootPose, preparePose))
                .setLinearHeadingInterpolation(shootPose.getHeading(), preparePose.getHeading())
                .build();
        drivePrepGetFirstPos = follower.pathBuilder()
                .addPath(new BezierLine(preparePose, fraPose))
                .setLinearHeadingInterpolation(preparePose.getHeading(), fraPose.getHeading())
                .build();
        driveGetFirstShootPos = follower.pathBuilder()
                .addPath(new BezierLine(fraPose, shootPose))
                .setLinearHeadingInterpolation(fraPose.getHeading(), shootPose.getHeading())
                .build();
    }

    public void statePathUpdate() {
        switch(pathState) {
            case DRIVE_STARTPOS_SHOOTPOS:
                follower.followPath(driveStartPosShootPos, true);
                setPathState(PathState.SHOOT_PRELOAD); //reset the timer and make a new state
                break;
            case SHOOT_PRELOAD:
                // ADD FLYWHEEL LOGIC
                // and check that 5 seconds has elasped
                if (!follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 5) {
                    // add logic for flywheel shooter
                    follower.followPath(driveShootPrepFirstPos, true);
                    setPathState(PathState.DRIVE_SHOOTPOS_PREPFIRSTROWPOS);
                    telemetry.addLine("Done Path 1");
                    // transition to next state
                }
                break;
            case DRIVE_SHOOTPOS_PREPFIRSTROWPOS:
                // preparing to get first row of artifacts
                if (!follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 7) {
                    follower.followPath(drivePrepGetFirstPos, true);
                    setPathState(PathState.DRIVE_PREPFIRSTPOS_GETFIRSTPOS);
                    telemetry.addLine("Done Path 2");
                }
                break;
            case DRIVE_PREPFIRSTPOS_GETFIRSTPOS:
                // get logic for the intake so that while the robot is moving, intake is on
                if (!follower.isBusy() && pathTimer.getElapsedTimeSeconds() > 9) {
                    follower.followPath(driveGetFirstShootPos, true);
                    setPathState(PathState.DRIVE_GETFIRSTPOS_SHOOTPOS);
                    telemetry.addLine("Done Path 3");
                }
                break;
            case DRIVE_GETFIRSTPOS_SHOOTPOS:
                if (!follower.isBusy()) {
                    telemetry.addLine("Done all paths!");
                }
            default:
                telemetry.addLine("No State Commanded");
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.resetTimer();
    }

    @Override
    public void init() {
        pathState = PathState.DRIVE_STARTPOS_SHOOTPOS;
        pathTimer = new Timer();
        opModeTimer = new Timer();
        follower = Constants.createFollower(hardwareMap);
        // add in any other init mechanics
        buildPaths();
        follower.setPose(startPose);
    }

    public void start() {
        opModeTimer.resetTimer();
        setPathState(pathState);
    }

    @Override
    public void loop() {
        follower.update();
        statePathUpdate();

        // Telemetry for tuning autonomous
        telemetry.addData("Path State", pathState.toString());
        telemetry.addData("X", follower.getPose().getX());
        telemetry.addData("Y", follower.getPose().getY());
        telemetry.addData("Heading", follower.getPose().getHeading());
        telemetry.addData("Path Time", pathTimer.getElapsedTimeSeconds());
    }
}
