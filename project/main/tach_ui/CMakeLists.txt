SET(SOURCES ui_style.c
    screens/style_modern.c
    screens/style_classic.c
    screens/style_lcars.c
    fonts/ui_font_antonio_36.c
    fonts/ui_font_antonio_60.c
    fonts/ui_font_antonio_200.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    images/ui_img_1656279599.c
    images/ui_img_sti_logo_png.c
    fonts/ui_font_DotoLarge.c
    fonts/ui_font_Doto_48.c
    fonts/school_bell_48.c
    fonts/ui_font_Montserrat_120.c
    fonts/ui_font_Montserrat_48.c)

add_library(ui ${SOURCES})
