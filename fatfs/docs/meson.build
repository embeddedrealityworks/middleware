alldocs += custom_target('fatfs-manual', input: 'index.adoc', output: 'manual', command: adoc_cmd)

fatfs_doxyfile = configure_file(
    input: doxyfile_in,
    output: 'Doxyfile',
    configuration: configuration_data(doxy_base + {
        'PROJECT_NAME': 'fatfs',
        'PROJECT_BRIEF': 'FAT12/16/32 file system',
        'PROJECT_BUNDLE_ID': 'com.embeddedrealityworks.middleware.fatfs',
        'PROJECT_INPUT': meson.project_source_root() / 'fatfs' / 'include',
        'PROJECT_OUTPUT': meson.current_build_dir(),
    }),
)
alldocs += custom_target(
    'fatfs-api',
    output: 'html',
    command: [doxygen, fatfs_doxyfile],
    build_always_stale: true,
    build_by_default: false,
)
