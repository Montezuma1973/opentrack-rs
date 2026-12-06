include(opentrack-opencv)

find_package(OpenCV QUIET)
find_package(ONNXRuntime QUIET)
find_package(RealSense2 QUIET)

if(NOT RealSense2_FOUND)
    message(WARNING "tracker-realsense-d455: Intel RealSense SDK 2.0 (librealsense2) not found. Set -DSDK_REALSENSE2=...")
endif()
if(NOT OpenCV_FOUND)
    message(WARNING "tracker-realsense-d455: OpenCV not found. Set -DOpenCV_DIR=...")
endif()
if(NOT ONNXRuntime_FOUND)
    message(WARNING "tracker-realsense-d455: ONNX Runtime not found. Set -DONNXRuntime_DIR=...")
endif()

if(RealSense2_FOUND AND OpenCV_FOUND AND ONNXRuntime_FOUND)
    if(MSVC)
        add_compile_options(-EHsc)
        add_definitions(-D_HAS_EXCEPTIONS=1)
    endif()

    otr_module(tracker-realsense-d455)

    target_link_libraries(${self} PRIVATE
        realsense2::realsense2
        onnxruntime::onnxruntime
        opentrack-cv
        opencv_core
        opencv_imgproc
        ${OTR_OPENCV_CALIB_MODULES}
        opencv_objdetect
    )

    target_include_directories(${self} SYSTEM PRIVATE
        ${OpenCV_INCLUDE_DIRS}
    )

    if(WIN32)
        otr_install_lib("${RealSense2_RUNTIME}" ".")
        otr_install_lib("${ONNXRuntime_RUNTIME}" ".")
        if(TARGET opencv_world)
            install(FILES "$<TARGET_FILE:opencv_world>"
                    DESTINATION "."
                    PERMISSIONS ${opentrack-perms-exec})
        endif()
    endif()

    set(_d455_models_dir "${CMAKE_SOURCE_DIR}/contrib/realsense-d455")
    if(EXISTS "${_d455_models_dir}/face_landmark.onnx")
        install(
            FILES "${_d455_models_dir}/face_landmark.onnx"
            DESTINATION "${opentrack-libexec}/models/realsense-d455"
            PERMISSIONS ${opentrack-perms-file}
        )
    endif()
    if(EXISTS "${_d455_models_dir}/face_detection_yunet_2023mar.onnx")
        install(
            FILES "${_d455_models_dir}/face_detection_yunet_2023mar.onnx"
            DESTINATION "${opentrack-libexec}/models/realsense-d455"
            PERMISSIONS ${opentrack-perms-file}
        )
    endif()
endif()
