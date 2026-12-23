asciidoctor = find_program('asciidoctor', required: false)
# 1.18: the page layout and C++20 concept fixes need a recent one.
doxygen = find_program('doxygen', version: '>=1.18', required: false)

if doxygen.found()
    subproject('hal') # its Doxygen styles; midi alone does not bring it in
    doxyfile = configure_file(
        input: 'doxygen/Doxyfile.in',
        output: 'Doxyfile',
        configuration: {
            'PROJECT_NAME': meson.project_name(),
            'PROJECT_VERSION': meson.project_version(),
            'SOURCE_ROOT': meson.project_source_root(),
            'DOXYGEN_DIR': meson.current_source_dir() / 'doxygen',
            'HAL_DOXYGEN_DIR': meson.project_source_root() / 'subprojects/hal/docs/doxygen',
            'OUTPUT_DIR': meson.current_build_dir(),
        },
    )

    api_target = custom_target(
        'reference',
        command: [doxygen, '@INPUT@'],
        input: doxyfile,
        output: 'reference',
        # It finds the headers itself, so ninja cannot tell when they change.
        build_always_stale: true,
    )
else
    message('doxygen 1.18 or newer not found, skipping api documentation build')
endif

if asciidoctor.found()
    # The manual links to the reference when there is one.
    api_args = []
    api_deps = []
    if doxygen.found()
        api_args = ['-a', 'api=../reference']
        api_deps = [api_target]
    endif

    adoc_files = files('index.adoc')

    adoc_target = custom_target(
        'adocs',
        command: [
            asciidoctor,
            '-b',
            'html5',
            '-d',
            'book',
            '--failure-level',
            'ERROR',
            '-r',
            'asciidoctor-diagram',
            '-a',
            'release-version=@0@'.format(meson.project_version()),
            api_args,
            '@INPUT@',
            '-D',
            '@OUTPUT@',
        ],
        input: adoc_files,
        depends: api_deps,
        depend_files: files(
            'fatfs/design.adoc',
            'fatfs/intro.adoc',
            'fatfs/names.adoc',
            'fatfs/status.adoc',
            'fwupdate/intro.adoc',
            'fwupdate/status.adoc',
            'midi/intro.adoc',
            'midi/status.adoc',
            'midi/transports.adoc',
            'usb/design.adoc',
            'usb/intro.adoc',
            'usb/status.adoc',
        ),
        output: 'manual',
    )
else
    message('asciidoctor not found, skipping documentation build')
endif
