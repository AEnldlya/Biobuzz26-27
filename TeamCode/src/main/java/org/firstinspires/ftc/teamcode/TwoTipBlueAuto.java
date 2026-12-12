package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Entire red routine rotated 180 degrees, with the same mechanism timings and shutdown. */
@Autonomous(name = "Two Tip Blue Auto", group = "Biobuzz", preselectTeleOp = "Blue Scrimage TeleOp")
public class TwoTipBlueAuto extends TwoTipRedAuto {
    @Override protected Alliance alliance() { return Alliance.BLUE; }
}
