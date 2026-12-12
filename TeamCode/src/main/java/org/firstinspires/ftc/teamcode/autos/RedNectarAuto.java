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

/** Red nectar side, paths only, no mechanisms. */
@Autonomous(name = "RedNectarAuto", group = "Autonomous")
public class RedNectarAuto extends OpMode {

    private static final double INTAKE_FLOWER_TIMEOUT = 3; // s; intake flower path not done by then goes to its shot

    private enum State { GARDEN, GARDEN_WAIT, SHOOT, PREP_FLOWER, INTAKE_FLOWER, INTAKE_WAIT, SHOOT_2, PARK, PARK_WAIT, DONE }

    private Follower follower;
    private State state;
    private final ElapsedTime timer = new ElapsedTime(); // states run one at a time, so one timer covers them all

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38.000, 10.300, -180);
    private final Pose garden = poseFactory.of(12.000, 10.300, 0);
    private final Pose shoot = poseFactory.of(38.000, 14.812, 0);
    private final Pose prepFlower = poseFactory.of(22.577, 48.499, 0);
    private final Pose flower = poseFactory.of(17.100, 48.499, 0);
    private final Pose park = poseFactory.of(14.770, 93.972, 0);

    // Entering a state starts its path or wait once
    private void setState(State next) {
        state = next;
        timer.reset();
        switch (next) {
            case GARDEN:        follower.follow(gardenPath());        break;
            case SHOOT:         follower.follow(shootPath());         break;
            case PREP_FLOWER:   follower.follow(prepFlowerPath());    break;
            case INTAKE_FLOWER: follower.follow(intakeFlowerPath());  break;
            case SHOOT_2:       follower.follow(shoot2Path());        break;
            case PARK:          follower.follow(parkPath());          break;
            case DONE:          follower.hold(follower.pose()); break; // hold the end pose until the driver stops the OpMode
            default:            break; // wait states only use the timer
        }
    }

    private void updateStateMachine() {
        switch (state) {
            case GARDEN:        if (!follower.isBusy()) setState(State.GARDEN_WAIT);   break;
            case GARDEN_WAIT:   if (timer.milliseconds() > 300) setState(State.SHOOT); break;
            case SHOOT:         if (!follower.isBusy()) setState(State.PREP_FLOWER);   break;
            case PREP_FLOWER:   if (!follower.isBusy()) setState(State.INTAKE_FLOWER); break;
            case INTAKE_FLOWER: // stuck past the timeout: go shoot (SHOOT_2's path replaces this one)
                if (timer.seconds() > INTAKE_FLOWER_TIMEOUT) setState(State.SHOOT_2);
                else if (!follower.isBusy()) setState(State.INTAKE_WAIT);
                break;
            case INTAKE_WAIT:   if (timer.milliseconds() > 1000) setState(State.SHOOT_2); break;
            case SHOOT_2:       if (!follower.isBusy()) setState(State.PARK);          break;
            case PARK:          if (!follower.isBusy()) setState(State.PARK_WAIT);     break;
            case PARK_WAIT:     if (timer.milliseconds() > 1000) setState(State.DONE); break;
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
        setState(State.GARDEN);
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

    public Path gardenPath() {
        return Paths.line(start, garden).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(25.0));
    }

    public Path shootPath() {
        return Paths.line(garden, shoot).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path prepFlowerPath() {
        return Paths.line(shoot, prepFlower).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(35.0));
    }

    public Path intakeFlowerPath() {
        return Paths.line(prepFlower, flower).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path shoot2Path() {
        return Paths.line(flower, shoot).constant(Math.toRadians(180));
    }

    public Path parkPath() {
        return Paths.line(shoot, park).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }
}