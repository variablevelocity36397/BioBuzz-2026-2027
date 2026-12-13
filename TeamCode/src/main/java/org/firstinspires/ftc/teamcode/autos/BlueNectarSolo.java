package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsytems.AimTable;

/** RedNectarSolo rotated 180 deg about the field center (see RedNectarSolo.alliance()). */
@Autonomous(name = "BlueNectarSolo", group = "Autonomous")
public class BlueNectarSolo extends RedNectarSolo {
    @Override
    protected AimTable.Alliance alliance() { return AimTable.Alliance.BLUE; }
}
