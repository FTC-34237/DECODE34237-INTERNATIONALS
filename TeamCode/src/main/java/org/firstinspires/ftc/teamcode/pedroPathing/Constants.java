package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PredictiveBrakingCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    // ── Goal poses ────────────────────────────────────────────────────────
    public static final double GOAL_CLOSE_X       = 132;
    public static final double GOAL_CLOSE_Y       = 138;
    public static final double GOAL_FAR_X         = 133;
    public static final double GOAL_FAR_Y         = 133;
    public static final double GOAL_DEFAULT_X     = 144;
    public static final double GOAL_DEFAULT_Y     = 144;
    public static final double GOAL_DEFAULT_X_BLUE = 0;
    public static final double GOAL_DEFAULT_Y_BLUE = 144;
    public static final double GOAL_ZONE_Y        = 48;
    public static final double GOAL_ZONE_X        = 72;

    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(15)
            .headingPIDFCoefficients(new PIDFCoefficients(1.1,0.0, 0.02, 0.01))
            .predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(0.09, 0.05938, 0.002386))
            .centripetalScaling(0)
            ;

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(15)
            .rightFrontMotorName("fr")
            .rightRearMotorName("rr")
            .leftRearMotorName("rl")
            .leftFrontMotorName("fl")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .xVelocity(72.60)
            .yVelocity(52.25);

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-1.97)
            //forwardy = -1.97
            .strafePodX(-7.087)
            //strafex = 18cm
            .distanceUnit(DistanceUnit.INCH)
            .hardwareMapName("pinpoint")
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}
