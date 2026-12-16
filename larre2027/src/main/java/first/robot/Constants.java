package first.robot;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;

public final class Constants {
    public static final class GENERAL_MOTOR {
        public static final ResetMode CONFIGURATION_RESET_MODE = ResetMode.kNoResetSafeParameters;
        public static final PersistMode CONFIGURATION_PERSIST_MODE = PersistMode.kNoPersistParameters;
    }
}
