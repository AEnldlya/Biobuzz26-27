package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Same controls and reset-gated startup as Red Scrimage, targeting the blue nets. */
@TeleOp(name = "Blue Scrimage TeleOp", group = "Biobuzz")
public class BlueScrimageTeleOp extends TeleOpScrimage {
    @Override protected Alliance alliance() { return Alliance.BLUE; }
}
