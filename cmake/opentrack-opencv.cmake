include(opentrack-boilerplate)
find_package(OpenCV QUIET)

if(OpenCV_FOUND)
    if(TARGET opencv_world AND NOT TARGET opencv_core)
        foreach(_mod opencv_core opencv_imgproc opencv_calib3d opencv_features2d
                     opencv_highgui opencv_imgcodecs opencv_video opencv_videoio
                     opencv_objdetect opencv_dnn)
            if(NOT TARGET ${_mod})
                add_library(${_mod} INTERFACE)
                target_link_libraries(${_mod} INTERFACE opencv_world)
            endif()
        endforeach()
        if(WIN32)
            install(FILES "$<TARGET_FILE:opencv_world>"
                    DESTINATION "."
                    PERMISSIONS ${opentrack-perms-exec})
        endif()
    endif()

    # OpenCV 5.0 split the calib3d module into calib, geometry, stereo, and
    # ptcloud, and renamed features2d to features. The opencv_calib3d and
    # opencv_features2d CMake targets no longer exist in OpenCV 5.
    #
    # Detect availability via TARGET checks (the two module sets are mutually
    # exclusive across OpenCV 4 and 5) rather than version-string parsing.
    # On OpenCV 4 these expand to exactly the previous target names, so
    # existing behavior is unchanged.
    if(TARGET opencv_calib3d)
        set(OTR_OPENCV_CALIB_MODULES opencv_calib3d)
        set(OTR_OPENCV_FEATURES_MODULES opencv_features2d)
    elseif(TARGET opencv_calib)
        set(OTR_OPENCV_CALIB_MODULES opencv_calib opencv_geometry)
        set(OTR_OPENCV_FEATURES_MODULES opencv_features)
    else()
        set(OTR_OPENCV_CALIB_MODULES "")
        set(OTR_OPENCV_FEATURES_MODULES "")
    endif()

    if(TARGET opencv_world)
        otr_install_pdb_for_imported_target(opencv_world)
    else()
        foreach(i ${OTR_OPENCV_CALIB_MODULES} opencv_core opencv_highgui opencv_imgcodecs
                opencv_imgproc opencv_video opencv_videoio)
            otr_install_pdb_for_imported_target(${i})
        endforeach()
    endif()
endif()
