idf_component_register(
    SRCS 
        "main.c"
        "ble_style.c"
        "update/update.c"
        "update/update_bundle.c"
        "update/ble_update.c"
        "update/gu_protocol.c"
        "update/gu_sender.c"
        "tach_ui/ui.c"
        "tach_ui/ui_style.c"
        "tach_ui/screens/style_modern.c"
        "tach_ui/screens/style_classic.c"
        "tach_ui/screens/style_lcars.c"
        "tach_ui/fonts/ui_font_antonio_36.c"
        "tach_ui/fonts/ui_font_antonio_60.c"
        "tach_ui/fonts/ui_font_antonio_200.c"
        "tach_ui/fonts/ui_font_terrain_30.c"
        "tach_ui/fonts/ui_font_terrain_40.c"
        "tach_ui/fonts/ui_font_terrain_48.c"
        "tach_ui/fonts/ui_font_terrain_250.c"
        "tach_ui/images/ui_img_1656279599.c"
        "tach_ui/fonts/ui_font_DotoLarge.c"
        "tach_ui/fonts/ui_font_Doto_48.c"
        "tach_ui/fonts/school_bell_48.c"
        "tach_ui/fonts/ui_font_Montserrat_120.c"
        "tach_ui/fonts/ui_font_Montserrat_48.c"
        "tach_ui/images/ui_img_sti_logo_png.c"
        "tach_ui/boot/boot_screen.c"
        "odometer/odometer.c"

    INCLUDE_DIRS
        "./tach_ui"
        "./odometer"
        "."
    
)

idf_component_get_property(LVGL_LIB lvgl__lvgl COMPONENT_LIB)
target_compile_options(
    ${LVGL_LIB} 
    PRIVATE 
        -DLV_LVGL_H_INCLUDE_SIMPLE
        -DLV_USE_DEMO_MUSIC
)
