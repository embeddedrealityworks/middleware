alldocs += custom_target('fwupdate-manual', input: 'index.adoc', output: 'manual', command: adoc_cmd)

fwupdate_doxyfile = configure_file(
    input: doxyfile_in,
    output: 'Doxyfile',
    configuration: configuration_data(doxy_base + {
        'PROJECT_NAME': 'fwupdate',
        'PROJECT_BRIEF': 'Firmware update: stage, CRC check, install',
        'PROJECT_BUNDLE_ID': 'com.embeddedrealityworks.middleware.fwupdate',
        'PROJECT_INPUT': meson.project_source_root() / 'fwupdate' / 'include',
        'PROJECT_OUTPUT': meson.current_build_dir(),
    }),
)
alldocs += custom_target(
    'fwupdate-api',
    output: 'html',
    command: [doxygen, fwupdate_doxyfile],
    build_always_stale: true,
    build_by_default: false,
)
