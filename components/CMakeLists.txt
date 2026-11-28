set(src_dirs
            GIMBAL
            ENCODER
            KEY
            CAMERA
            LCD)

set(include_dirs
            GIMBAL
            ENCODER
            KEY
            CAMERA
            LCD)

set(requires
            driver
            esp_lcd
            esp32-camera)

idf_component_register(SRC_DIRS ${src_dirs} INCLUDE_DIRS ${include_dirs} REQUIRES ${requires})

component_compile_options(-ffast-math -O3)
