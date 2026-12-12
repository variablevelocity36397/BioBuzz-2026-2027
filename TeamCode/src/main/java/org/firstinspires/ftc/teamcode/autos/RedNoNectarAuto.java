package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Red no-nectar side, paths only, no mechanisms. */
@Autonomous(name = "NoRedNectarAuto", group = "Autonomous")
public class RedNoNectarAuto extends OpMode {

    private enum State { PREP_FLOWER, INTAKE_FLOWER, INTAKE_WAIT, PARK, DONE }

    private Follower follower;
    private State state;
    private final ElapsedTime timer = new ElapsedTime(); // states run one at a time, so one timer covers them all

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(63.000, 132.000, -90);
    private final Pose prepFlower = poseFactory.of(49.000, 113.229, 0);
    private final Pose flower = poseFactory.of(49.000, 127.264, 0);
    private final Pose park = poseFactory.of(14.115, 123.175, 0);

    // Entering a state starts its path or wait once
    private void setState(State next) {
        state = next;
        timer.reset();
        switch (next) {
            case PREP_FLOWER:   follower.follow(prepFlowerPath());   break;
            case INTAKE_FLOWER: follower.follow(intakeFlowerPath()); break;
            case PARK:          follower.follow(parkPath());         break;
            case DONE:          follower.hold(follower.pose()); break; // hold the end pose until the driver stops the OpMode
            default:            break; // wait states only use the timer
        }
    }

    private void updateStateMachine() {
        switch (state) {
            case PREP_FLOWER:   if (!follower.isBusy()) setState(State.INTAKE_FLOWER);  break;
            case INTAKE_FLOWER: if (!follower.isBusy()) setState(State.INTAKE_WAIT);    break;
            case INTAKE_WAIT:   if (timer.milliseconds() > 1000) setState(State.PARK);  break;
            case PARK:          if (!follower.isBusy()) setState(State.DONE);           break;
            case DONE:          break;
        }
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        setState(State.PREP_FLOWER);
    }

    @Override
    public void loop() {
        follower.update();
        updateStateMachine();

        telemetry.addData("state", state);
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
    }

    public Path prepFlowerPath() {
        return Paths.line(start, prepFlower).linear(Math.toRadians(-90), Math.toRadians(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path intakeFlowerPath() {
        return Paths.line(prepFlower, flower).linear(Math.toRadians(90), Math.toRadians(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path parkPath() {
        return Paths.line(flower, park).linear(Math.toRadians(90), Math.toRadians(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }
}