file(GLOB sms_root_srcs  "*.c")
file(GLOB sms_cpu_srcs   "cpu/*.c")
file(GLOB sms_sound_srcs "sound/*.c")

idf_component_register(
    SRCS
        ${sms_root_srcs}
        ${sms_cpu_srcs}
        ${sms_sound_srcs}
    INCLUDE_DIRS
        "."
        "cpu"
        "sound"
    REQUIRES
        esp_rom
        esp_common
)

target_compile_options(${COMPONENT_LIB} PRIVATE
    -O3
    -Wno-array-bounds
    -Wno-format
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-unused-but-set-variable
    -Wno-maybe-uninitialized
    -Wno-implicit-fallthrough
    -Wno-sign-compare
)