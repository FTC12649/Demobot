package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.pedropathing.utils.Control;
import com.pedropathing.utils.Pair;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.telemetry.TelemetryTable;
import org.firstinspires.ftc.teamcode.control.LockController;
import org.firstinspires.ftc.teamcode.control.PredictiveController;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Foresight;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.Profiler;

import java.util.function.Supplier;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.utils.Angle.normalizeSigned;

@Config
public class Drivetrain {
    public static double snapAngle = 15;
    public static double minForwardVoltage = 1.08 * 0.9;
    public static double minLateralVoltage = 1.56 * 0.9;
    public static double minTurnVoltage = 1.21 * 0.9;
    public static double joystickDeadZone = 0.025;
    public static double translationExponent = 2.5;
    public static double turnExponent = 2.5;
    public static double relativeDriveOffsetRadians = 0;
    public static double headingP = 0;
    public static double headingD = 0;
    public static double headingS = 0;
    public static double headingDeadZone = 1;
    public static boolean usePredictiveHeading = true;

    private static Pose transferPose = null;
    public final Follower follower;
    private final Context context;
    private final TelemetryTable table = Telemetry.table("Drivetrain");

    public static final PredictiveController.Coefficients headingLockCoefficients = new PredictiveController.Coefficients(1.5, Constants.foresightConfig.headingBrakeCoefficients.get().x(), Constants.foresightConfig.headingBrakeCoefficients.get().y(), true);
    public static final PredictiveController.Coefficients xLockCoefficients = new PredictiveController.Coefficients(0.1, Constants.foresightConfig.linearBrakeCoefficients.get().get(0, 0), Constants.foresightConfig.quadraticBrakeCoefficients.get().get(0, 0), false);
    public static final PredictiveController.Coefficients yLockCoefficients = new PredictiveController.Coefficients(0.1, Constants.foresightConfig.linearBrakeCoefficients.get().get(1, 1), Constants.foresightConfig.quadraticBrakeCoefficients.get().get(1, 1), false);

    private final LockController headingLock;
    private final LockController xLock;
    private final LockController yLock;

    private final Profiler profiler;

    // True from the last driver input until the whole robot has stopped
    private boolean waitingForStop = true;
    private boolean isBraking = false;

    public Drivetrain(Context context) {
        follower = Constants.create(context.hardwareMap);
        //if (transferPose != null) follower.setPose(transferPose);
        this.context = context;
        profiler = context.profiler;

        Controller xController = new PredictiveController(() -> xLockCoefficients);
        Controller yController = new PredictiveController(() -> xLockCoefficients); //X LOCK TRY THIS
        Controller headingController;

        if (usePredictiveHeading) {
            headingController = new PredictiveController(() -> headingLockCoefficients)
                    .plus(staticDeadZoneFeedforward(() -> minTurnVoltage / context.getVoltage(), () -> Math.toRadians(headingDeadZone)));
        }
        else {
            headingController = Controller.sum(
                    Controller.proportional(() -> headingP),
                    Controller.derivative(() -> headingD),
                    staticDeadZoneFeedforward(() -> headingS, () -> headingDeadZone)
            );
        }

        headingLock = new LockController(headingController, joystickDeadZone, 0.5);
        xLock = new LockController(xController, joystickDeadZone, 0.5);
        yLock = new LockController(yController, joystickDeadZone, 0.5);

        initializeLocks();
    }

    boolean isLockingX;
    boolean isLockingY;
    boolean isLockingHeading;

    boolean waitingForXLock = true;
    boolean waitingForYLock = true;
    boolean waitingForHeadingLock = true;

    double headingTarget;
    double xTarget;
    double yTarget;

    private Vector2D anchor = Vector2D.zero(); // field-frame hold point
    private double lockDirection = 0;

    public void drive(double forward, double lateral, double turn) {
        double heading = follower.pose().heading();
        double voltage = context.getVoltage();
        Velocity velocity = follower.velocity();

        double scaledTurn = scaleInput(turn, minTurnVoltage / voltage, joystickDeadZone, turnExponent);

// use the target heading while holding, so bumps don't rotate the drive direction
        boolean holdingHeading = isLockingHeading && Math.abs(scaledTurn) <= joystickDeadZone;
        double snapHeading = holdingHeading ? headingTarget : heading;

        Vector2D robotInput = Vector2D.cartesian(forward, lateral)
                .rotate(-snapHeading - relativeDriveOffsetRadians);

        Vector2D snappedInput = snapToAxis(robotInput);
        Vector2D scaledFieldInput = scaleTranslationInput(snappedInput).rotate(snapHeading);

        boolean translating = scaledFieldInput.magnitude() > joystickDeadZone;
        boolean newLine = false;
        if (translating) {
            double direction = -scaledFieldInput.theta();
            if (Math.abs(normalizeSigned(direction - lockDirection)) > Math.toRadians(8)) {
                lockDirection = direction;
                newLine = true;
            }
        }
        double inputDirection = lockDirection; // stays fixed despite stick wobble

        Vector2D rotatedFieldInput = scaledFieldInput.rotate(inputDirection);
        Vector2D rotatedVelocity = velocity.toVector2D().rotate(inputDirection);

        boolean turnInput = Math.abs(scaledTurn) > joystickDeadZone;
        boolean hasInput = translating || turnInput;

        if (hasInput) {
            waitingForStop = true;
        } else if (xLock.isSettled(velocity.vx) && yLock.isSettled(velocity.vy) && headingLock.isSettled(velocity.omega)) {
            waitingForStop = false;
        }

        isBraking = !hasInput && waitingForStop;

        Foresight foresight = (Foresight) follower.algorithm();

        Pose projectedPose = follower.pose().plus(foresight.getBrakeDisplacement(follower.twist(), follower.pose().heading()));

        // ---- heading lock ----
        if (turnInput) { // || isBraking if you don't want it to correct after braking
            waitingForHeadingLock = true;
            isLockingHeading = false;
        } else if (waitingForHeadingLock && headingLock.isSettled(velocity.omega)) {
            headingTarget = follower.pose().heading();
            waitingForHeadingLock = false;
            isLockingHeading = true;
        }

        if (isLockingHeading && !isBraking) {
            double headingError = normalizeSigned(headingTarget - projectedPose.heading());
            double headingCorrection = foresight.config.headingFeedback.get().calculate(headingError) * foresight.config.holdPointHeadingScaling.get()
                    + foresight.config.headingStaticFF.get().calculate(headingError);
            boolean turnTowardsTarget = Angle.normalizeSigned(headingTarget - follower.pose().heading()) * follower.twist().omega > 0;
            scaledTurn = turnTowardsTarget
                    ? Control.clampBrakingPower(headingCorrection, follower.twist().omega, foresight.config.maxBrakingPower.get())
                    : headingCorrection;
        }

        // ---- translation locks ----
        // re-anchor the cross-track line if the drive direction changed
        // ---- translation locks ----
        Vector2D rotatedAnchor = anchor.rotate(inputDirection);
        Vector2D rotatedPose = follower.pose().toVector2D().rotate(inputDirection);

        if (translating || isBraking) {
            waitingForXLock = true;
            isLockingX = false;
        } else if (waitingForXLock && xLock.isSettled(rotatedVelocity.x())) {
            rotatedAnchor = Vector2D.cartesian(rotatedPose.x(), rotatedAnchor.y());
            waitingForXLock = false;
            isLockingX = true;
        }

        if (isBraking) {
            waitingForYLock = true;
            isLockingY = false;
        } else if ((translating && (newLine || !isLockingY))
                || (!translating && waitingForYLock && yLock.isSettled(rotatedVelocity.y()))) {
            // while driving, lock the line immediately
            rotatedAnchor = Vector2D.cartesian(rotatedAnchor.x(), rotatedPose.y());
            waitingForYLock = false;
            isLockingY = true;
        }

        anchor = rotatedAnchor.rotate(-inputDirection);

        // ---- translational correction (locked axes only) ----
        Vector2D position = projectedPose.toVector2D();
        Vector2D error = anchor.minus(position).rotate(inputDirection);
        Vector2D fieldError = Vector2D.cartesian(
                isLockingX ? error.x() : 0,
                isLockingY ? error.y() : 0
        ).rotate(-inputDirection);

        double dist = fieldError.magnitude();

        Vector2D translational = Vector2D.zero();
        if (dist >= 1e-3) {
            translational = foresight.translationalCorrection(
                            projectedPose, position.plus(fieldError), fieldError.div(dist))
                    .second()
                    .times(foresight.config.holdPointTranslationalScaling.get())
                    .rotate(inputDirection);
        }

        if (isLockingX && !isBraking) {
            rotatedFieldInput = Vector2D.cartesian(translational.x(), rotatedFieldInput.y());
        }
        if (isLockingY && !isBraking) {
            rotatedFieldInput = Vector2D.cartesian(rotatedFieldInput.x(), translational.y());
        }

        Vector2D robotOutput = rotatedFieldInput.rotate(-inputDirection).rotate(-heading);

        follower.manual(robotOutput.x(), robotOutput.y(), scaledTurn);
    }

    public void driveOld(double forward, double lateral, double turn) {
        double heading = follower.pose().heading();
        double voltage = context.getVoltage();
        Velocity velocity = follower.velocity();

        Vector2D robotInput = Vector2D.cartesian(forward, lateral)
                .rotate(-heading - relativeDriveOffsetRadians);

        Vector2D snappedInput = snapToAxis(robotInput);

        Vector2D scaledInput = scaleTranslationInput(snappedInput);
        double scaledTurn = scaleInput(
                turn,
                minTurnVoltage / voltage,
                joystickDeadZone,
                turnExponent
        );

        Vector2D scaledFieldInput = scaledInput.rotate(heading);
        double inputDirection = -scaledFieldInput.theta();
        Vector2D rotatedFieldInput = scaledFieldInput.rotate(inputDirection);
        Vector2D rotatedVelocity = velocity.toVector2D().rotate(inputDirection);

        boolean hasInput = scaledFieldInput.magnitude() > joystickDeadZone || Math.abs(scaledTurn) > joystickDeadZone;
        boolean xInput = Math.abs(rotatedFieldInput.x()) > joystickDeadZone;
        boolean yInput = Math.abs(rotatedFieldInput.y()) > joystickDeadZone;
        boolean turnInput = Math.abs(scaledTurn) > joystickDeadZone;

        if (hasInput) {
            waitingForStop = true;
        } else if (xLock.isSettled(velocity.vx) && yLock.isSettled(velocity.vy) && headingLock.isSettled(velocity.omega)) {
            waitingForStop = false;
        }

        isBraking = !hasInput && waitingForStop;

        Foresight foresight = (Foresight) follower.algorithm();

        Pose projectedPose = follower.pose().plus(foresight.getBrakeDisplacement(follower.twist(), follower.pose().heading()));

        if (turnInput) { // || isBraking if you dont want it to correct after braking
            waitingForHeadingLock = true;
            isLockingHeading = false;
        } else if (waitingForHeadingLock && headingLock.isSettled(velocity.omega)) {
            headingTarget = follower.pose().heading();
            waitingForHeadingLock = false;
            isLockingHeading = true;
        }
        if (isLockingHeading && !isBraking) {
            double headingError = normalizeSigned(headingTarget - projectedPose.heading());
            double headingCorrection = foresight.config.headingFeedback.get().calculate(headingError) * foresight.config.holdPointHeadingScaling.get()
                    + (foresight.config.headingStaticFF.get().calculate(headingError));
            boolean turnTowardsTarget = Angle.normalizeSigned(headingTarget - follower.pose().heading()) * follower.twist().omega > 0;
            scaledTurn = turnTowardsTarget ? Control.clampBrakingPower(headingCorrection, follower.twist().omega, foresight.config.maxBrakingPower.get()) : headingCorrection;
        }

        Vector2D pos = follower.pose().toVector2D().rotate(inputDirection);

        if (xInput || isBraking) {
            waitingForXLock = true;
            isLockingX = false;
        } else if (waitingForXLock && xLock.isSettled(rotatedVelocity.x())) {
            xTarget = pos.x();
            waitingForXLock = false;
            isLockingX = true;
        }

        if (yInput || isBraking) {
            waitingForYLock = true;
            isLockingY = false;
        } else if (waitingForYLock && yLock.isSettled(rotatedVelocity.y())) {
            yTarget = pos.y();
            waitingForYLock = false;
            isLockingY = true;
        }

        Vector2D target = Vector2D.cartesian(xTarget, yTarget);
        Vector2D displacement = target.minus(projectedPose.toVector2D().rotate(inputDirection));
        double dist = displacement.magnitude();

        Vector2D translational = Vector2D.zero();
        if (dist < 1e-3) {
        } else {
            Vector2D closestTangent = displacement.div(dist);

            Pair<Double, Vector2D> translationalResult =
                    foresight.translationalCorrection(projectedPose.toVector2D().rotate(inputDirection).toPose().withHeading(projectedPose.heading()), target, closestTangent);
            translational = translationalResult.second().times(foresight.config.holdPointTranslationalScaling.get());
        }
        if (isLockingX && !isBraking) {
            rotatedFieldInput = Vector2D.cartesian(translational.x(), rotatedFieldInput.y());
        }
        if (isLockingY && !isBraking) {
            rotatedFieldInput = Vector2D.cartesian(rotatedFieldInput.x(), translational.y());
        }

        Vector2D robotOutput = rotatedFieldInput.rotate(-inputDirection).rotate(-heading);

        follower.manual(robotOutput.x(), robotOutput.y(), scaledTurn);
//
//            boolean forwardTowardsTarget = robotDisplacement.x() * state.twist().vx > 0;
//            boolean strafeTowardsTarget = robotDisplacement.y() * state.twist().vy > 0;
//            boolean turnTowardsTarget = Angle.normalizeSigned(target.heading() - state.pose().heading()) * state.twist().omega > 0;
//
//            double forward = forwardTowardsTarget ?
//                    Control.clampBrakingPower(robotFrameDrivePower.x(), state.twist().vx, config.maxBrakingPower.get()) : robotFrameDrivePower.x();
//
//            double strafe = strafeTowardsTarget ?
//                    Control.clampBrakingPower(robotFrameDrivePower.y(), state.twist().vy, config.maxBrakingPower.get()) : robotFrameDrivePower.y();
//
//            double turn = turnTowardsTarget ?
//                    Control.clampBrakingPower(headingPower, state.twist().omega, config.maxBrakingPower.get()) : headingPower;
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
        follower.update();
        headingLock.reset();
        xLock.reset();
        yLock.reset();
        initializeLocks();
    }

    public void initializeLocks() {
        headingLock.initialize(follower.pose().heading());
        xLock.initialize(follower.pose().x());
        yLock.initialize(follower.pose().y());
    }

    public static void setTransferPose(Pose pose) {
        transferPose = pose;
    }

//    public void drive(double forward, double lateral, double turn) {
//        double heading = follower.pose().heading();
//        double voltage = context.getVoltage();
//        Velocity velocity = follower.velocity();
//
//        Vector2D robotInput = Vector2D.cartesian(forward, lateral)
//                .rotate(-heading - relativeDriveOffsetRadians);
//
//        Vector2D snappedInput = snapToAxis(robotInput);
//
//        Vector2D scaledInput = scaleTranslationInput(snappedInput);
//        double scaledTurn = scaleInput(
//                turn,
//                minTurnVoltage / voltage,
//                joystickDeadZone,
//                turnExponent
//        );
//
//        Vector2D fieldInput = snappedInput.rotate(heading);
//        Vector2D scaledFieldInput = scaledInput.rotate(heading);
//
//        boolean hasInput = scaledFieldInput.magnitude() > joystickDeadZone || Math.abs(turn) > joystickDeadZone;
//        boolean xInput = scaledFieldInput.x() > joystickDeadZone;
//        boolean yInput = scaledFieldInput.y() > joystickDeadZone;
//        boolean turnInput = Math.abs(turn) > joystickDeadZone;
//
//        if (hasInput) {
//            waitingForStop = true;
//        } else if (xLock.isSettled(velocity.vx) && yLock.isSettled(velocity.vy) && headingLock.isSettled(velocity.omega)) {
//            waitingForStop = false;
//        }
//
//        isBraking = !hasInput && waitingForStop;
//
//        // if decelerating then dont hold
////        error = 0;
////        hasInput = Math.abs(input) > lockingInputThreshold;
////
////        if (hasInput) {
////            decelerating = true;
////            return scaledInput;
////        }
////
////        if (robotDecelerating) {
////            decelerating = true;
////            return 0;
////        }
////
////        if (decelerating) {
////            if (!isSettled(velocity)) return 0;
////            lockedTarget = current;
////            decelerating = false;
////            return 0;
////        }
////
////        error = lockedTarget - current;
////        return controller.calculate(lockedTarget, error, velocity);
//
//        double fieldX = xLock.getOutput(
//                fieldInput.x(),
//                scaledFieldInput.x(),
//                follower.pose().x(),
//                follower.velocity().vx,
//                isBraking
//        );
//
//        double fieldY = yLock.getOutput(
//                fieldInput.y(),
//                scaledFieldInput.y(),
//                follower.pose().y(),
//                follower.velocity().vy,
//                isBraking
//        );
//
//        double turnOutput = headingLock.getOutput(
//                turn,
//                scaledTurn,
//                heading,
//                follower.velocity().omega,
//                isBraking
//        );
//
//        Vector2D robotOutput = Vector2D.cartesian(fieldX, fieldY)
//                .rotate(-heading);
//
//        follower.manual(robotOutput.x(), robotOutput.y(), turnOutput);
//    }

    public static Controller staticDeadZoneFeedforward(double kS, double deadZone) {
        return (target, error) -> Math.abs(error) > deadZone ? kS * Math.signum(error) : 0;
    }

    public static Controller staticDeadZoneFeedforward(Supplier<Double> kS, Supplier<Double> deadZone) {
        return (target, error) -> Math.abs(error) > deadZone.get() ? kS.get() * Math.signum(error) : 0;
    }

    public static Controller deadZone(Controller controller, Supplier<Double> deadZone) {
        return (target, error) -> Math.abs(error) > deadZone.get() ? controller.calculate(target, error) : 0;
    }

    private static double scaleInput(double input, double minPower, double deadZone, double exponent) {
        if (Math.abs(input) <= deadZone) {
            return 0;
        }

        double normalizedInput = (Math.abs(input) - deadZone) / (1 - deadZone);

        return Math.signum(input) * (
                minPower + (1 - minPower) * Math.pow(normalizedInput, exponent)
        );
    }

    private Vector2D scaleTranslationInput(Vector2D input) {
        double magnitude = input.magnitude();

        if (magnitude <= joystickDeadZone) {
            return Vector2D.cartesian(0, 0);
        }

        double angle = input.theta();

        double minVoltage = Math.hypot(
                minForwardVoltage * Math.cos(angle),
                minLateralVoltage * Math.sin(angle)
        );

        double scaledMagnitude = scaleInput(
                Math.min(magnitude, 1),
                minVoltage / context.getVoltage(),
                joystickDeadZone,
                translationExponent
        );

        return Vector2D.polar(scaledMagnitude, angle);
    }

    private Vector2D snapToAxis(Vector2D vector) {
        double angle = vector.theta();
        double nearestAxis = Math.rint(angle / (Math.PI / 2)) * (Math.PI / 2);

        if (Math.abs(angle - nearestAxis) < Math.toRadians(snapAngle)) {
            return Vector2D.polar(vector.magnitude(), nearestAxis);
        }

        return vector;
    }

    public Pose pose() {
        return follower.pose();
    }

    public Velocity velocity() {
        return follower.velocity();
    }

    public Command follow(Path path) {
        return PedroCommands.follow(follower, path);
    }

    public Command periodic() {
        return infinite(() -> {
            profiler.start("Drivetrain Periodic");
            profiler.start("Follower Update");
            //if (!useBlaze)
            follower.update();
            profiler.end("Follower Update");
            transferPose = pose();

            profiler.start("Drivetrain Telemetry");
            table.log("Heading Target", headingLock.getLockedTarget());
            table.log("X Target", xLock.getLockedTarget());
            table.log("Y Target", yLock.getLockedTarget());
            table.log("decelerating", isBraking);
            table.log("waitingForStop", waitingForStop);
            table.log("Pose", follower.pose());
            table.log("Pose x", follower.pose().x());
            table.log("Pose y", follower.pose().y());
            table.log("Pose heading (deg)", Math.toDegrees(follower.pose().heading()));
            table.log("Velocity", follower.velocity());
            table.log("Heading Velocity", follower.velocity().omega);
            table.log("Heading Error", headingLock.getError());
            table.log("Heading Locking?", headingLock.isLocking());
            table.log("Speed", follower.velocity().linSpeed());
            table.log("Voltage", context.getVoltage());
            profiler.end("Drivetrain Telemetry");
            profiler.end("Drivetrain Periodic");
        });
    }
}
