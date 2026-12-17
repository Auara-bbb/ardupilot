#include "Copter.h"

#if COLLMOT_EXTENSIONS_ENABLED
const AP_Param::GroupInfo AC_CollMotFlockCtrl::var_info[] = {
    // @Param: FLOCK_OPTIONS
    // @DisplayName: CollMot Guided mode options
    // @Description: Optional Guided mode behaviour. Continuing on RC loss does not override the GCS failsafe.
    // @Bitmask: 0:All options,1:Continue Guided on RC loss,2:Keep current yaw mode when no yaw or yaw rate is specified
    // @User: Advanced
    AP_GROUPINFO("FLOCK_OPTIONS", 0, AC_CollMotFlockCtrl, _options, 0),

    AP_GROUPEND
};
#endif // COLLMOT_EXTENSIONS_ENABLED
