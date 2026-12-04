alldocs += custom_target('midi-manual', input: 'index.adoc', output: 'manual', command: adoc_cmd)

midi_doxyfile = configure_file(
    input: doxyfile_in,
    output: 'Doxyfile',
    configuration: configuration_data(doxy_base + {
        'PROJECT_NAME': 'midi',
        'PROJECT_BRIEF': 'MIDI on the Universal MIDI Packet',
        'PROJECT_BUNDLE_ID': 'com.embeddedrealityworks.middleware.midi',
        'PROJECT_INPUT': meson.project_source_root() / 'midi' / 'include',
        'PROJECT_OUTPUT': meson.current_build_dir(),
    }),
)
alldocs += custom_target(
    'midi-api',
    output: 'html',
    command: [doxygen, midi_doxyfile],
    build_always_stale: true,
    build_by_default: false,
)
