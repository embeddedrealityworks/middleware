alldocs += custom_target('usb-manual', input: 'index.adoc', output: 'manual', command: adoc_cmd)

usb_doxyfile = configure_file(
    input: doxyfile_in,
    output: 'Doxyfile',
    configuration: configuration_data(doxy_base + {
        'PROJECT_NAME': 'usb',
        'PROJECT_BRIEF': 'USB device stack',
        'PROJECT_BUNDLE_ID': 'com.embeddedrealityworks.middleware.usb',
        'PROJECT_INPUT': meson.project_source_root() / 'usb' / 'include',
        'PROJECT_OUTPUT': meson.current_build_dir(),
    }),
)
alldocs += custom_target(
    'usb-api',
    output: 'html',
    command: [doxygen, usb_doxyfile],
    build_always_stale: true,
    build_by_default: false,
)
