package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.psilynx.psikit.ftc.autolog.PsiKitNoAutoLog;

@PsiKitNoAutoLog
@Autonomous(name = "Replay - Red Alliance - Slot 2", group = Constants.MAIN_GROUP)
public final class RedReplaySlot2Op extends ReplayOp {
    public RedReplaySlot2Op() {
        super(false, 2);
    }
}
