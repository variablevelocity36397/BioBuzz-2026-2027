package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsytems.AimTable;

/** RedNectarAuto rotated 180 deg about the field center (see RedNectarAuto.alliance()). */
@Autonomous(name = "BlueNectarAuto", group = "Autonomous")
public class BlueNectarAuto extends RedNectarAuto {
    @Override
    protected AimTable.Alliance alliance() { return AimTable.Alliance.BLUE; }
}
