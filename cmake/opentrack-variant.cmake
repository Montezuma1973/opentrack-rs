include_guard(GLOBAL)

function(otr_init_variant)
    set_property(GLOBAL PROPERTY opentrack-variant "realsense-d455")
    set_property(GLOBAL PROPERTY opentrack-ident "opentrack-2.3")

    option(OPENTRACK_STREAMLINED_D455_BUILD
           "Build streamlined RealSense D455 suite (disables legacy trackers and unused protocols)"
           ON)

    if(OPENTRACK_STREAMLINED_D455_BUILD)
        set(subprojects
            "tracker-realsense-d455"
            "filter-accela"
            "filter-ewma2"
            "proto-ft"
            "proto-simconnect"
            "proto-vjoystick"
            "proto-udp"
            "options"
            "api"
            "compat"
            "logic"
            "input"
            "gui"
            "csv"
            "pose-widget"
            "spline"
            "qxt-mini"
            "macosx"
            "cv"
            "migration"
            "video"
            "opentrack"
            "contrib/profiles"
        )
    else()
        set(subprojects
            "tracker-*"
            "proto-*"
            "filter-*"
            "options"
            "api"
            "compat"
            "logic"
            "input"
            "gui"
            "main"
            "x-plane-plugin"
            "csv"
            "pose-widget"
            "spline"
            "qxt-mini"
            "macosx"
            "cv"
            "migration"
            "main-window"
            "video"
            "video-*"
            "opentrack"
        )
    endif()
    set_property(GLOBAL PROPERTY opentrack-subprojects "${subprojects}")
endfunction()
