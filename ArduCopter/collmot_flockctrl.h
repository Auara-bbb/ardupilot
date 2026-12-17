#pragma once

#include <AP_Param/AP_Param.h>

class AC_CollMotFlockCtrl {
public:
    AC_CollMotFlockCtrl() = default;
    CLASS_NO_COPY(AC_CollMotFlockCtrl);

    static const AP_Param::GroupInfo var_info[];

    enum class Option : uint32_t {
        ALL = 1U << 0,
        CONTINUE_GUIDED_ON_RC_LOSS = 1U << 1,
        KEEP_GUIDED_YAW = 1U << 2,
    };

    bool enabled(Option option) const
    {
        return _options.get() & (uint32_t(Option::ALL) | uint32_t(option));
    }

private:
    AP_Int32 _options;
};
