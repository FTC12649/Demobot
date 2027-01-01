package org.firstinspires.ftc.teamcode.util;

import android.content.Context;
import androidx.annotation.NonNull;
import com.pedropathing.math.Pose;
import com.qualcomm.ftccommon.FtcEventLoop;
import dev.frozenmilk.sinister.sdk.apphooks.OnCreateEventLoop;
import dev.nextftc.telemetry.Telemetry;
import dev.nextftc.util.struct.StructSchema;
import kotlin.jvm.JvmClassMappingKt;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import static dev.nextftc.util.struct.StructSchemaKt.structSchema;

public final class PoseStructs implements OnCreateEventLoop {
    public static final PoseStructs INSTANCE = new PoseStructs();

    private PoseStructs() {
    }

    private static final double halfField = 141.5 / 2;

    @Override
    public void onCreateEventLoop(@NonNull Context context, @NonNull FtcEventLoop ftcEventLoop) {
        register();
    }

    public static void register() {
        registerPose();
        registerEnums();
    }

    private static void registerPose() {
        StructSchema<Pose> translation = structSchema("Translation2d", b -> {
            b.float64("x", pose -> DistanceUnit.INCH.toMeters(-pose.y() + halfField));
            b.float64("y", pose -> DistanceUnit.INCH.toMeters(pose.x() - halfField));
            return null;
        });
        StructSchema<Pose> rotation = structSchema("Rotation2d", b -> {
            b.float64("value", pose -> pose.heading() + Math.PI / 2);
            return null;
        });
        StructSchema<Pose> ftcPose = structSchema("Pose2d", b -> {
            b.struct("translation", translation, p -> p);
            b.struct("rotation", rotation, p -> p);
            return null;
        });
        StructSchema<Pose> pedroPose = structSchema("PedroPose", b -> {
            b.float64("x", Pose::x);
            b.float64("y", Pose::y);
            b.float64("heading", Pose::heading);
            return null;
        });

        StructSchema<Pose> dualPose = structSchema("DualPose", b -> {
            b.struct("ftc", ftcPose, pose -> pose);
            b.struct("pedro", pedroPose, pose -> pose);
            return null;
        });

        Telemetry.getRegistry().getStructs()
                .register(JvmClassMappingKt.getKotlinClass(Pose.class), dualPose);
    }

    private static <E extends Enum<E>> void registerEnum(Class<E> type, String name) {
        StructSchema<E> schema = structSchema(name, b -> {
            b.float64("ordinal", value -> (double) value.ordinal());
            return null;
        });
        Telemetry.getRegistry().getStructs()
                .register(JvmClassMappingKt.getKotlinClass(type), schema);
    }

    private static void registerEnums() {
        Telemetry.getRegistry().getHandlers().register(
                JvmClassMappingKt.getKotlinClass(Enum.class),
                (table, name, value) -> table.log(name, value.toString())
        );
    }
}
