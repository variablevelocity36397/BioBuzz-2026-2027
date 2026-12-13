package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsytems.AimTable;

/** RedNoNectarAuto rotated 180 deg about the field center (see RedNoNectarAuto.alliance()). */
@Autonomous(name = "NoBlueNectarAuto", group = "Autonomous")
public class BlueNoNectarAuto extends RedNoNectarAuto {
    @Override
    protected AimTable.Alliance alliance() { return AimTable.Alliance.BLUE; }
}
