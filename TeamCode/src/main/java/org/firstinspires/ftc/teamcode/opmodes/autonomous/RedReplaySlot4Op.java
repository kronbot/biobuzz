package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.psilynx.psikit.ftc.autolog.PsiKitNoAutoLog;

@PsiKitNoAutoLog
@Autonomous(name = "Replay - Red Alliance - Slot 4", group = Constants.MAIN_GROUP)
public final class RedReplaySlot4Op extends ReplayOp {
    public RedReplaySlot4Op() {
        super(false, 4);
    }
}
