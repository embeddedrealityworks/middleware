project(
    'middleware',
    ['cpp'],
    version: '0.0.1',
    default_options: [
        'cpp_std=c++23',
        'cpp_eh=none',
        'cpp_rtti=false',
        'optimization=s',
        'warning_level=3',
        'debug=false',
        'strip=true',
    ],
    meson_version: '>=1.12',
)

# Header-only parts; -Dmiddlewares picks which. Each subdir adds its <part>_dep
# to deps.
deps = []
# Each part's docs/meson.build adds its manual (asciidoctor, as in hal).
build_docs = not meson.is_subproject() and get_option('docs')
asciidoc   = find_program('asciidoctor', required: false, disabler: true)
adoc_cmd   = [asciidoc, '-b', 'html5', '-d', 'book', '--failure-level', 'ERROR',
              '-r', 'asciidoctor-diagram',
              '-a', 'release-version=@0@'.format(meson.project_version()),
              '@INPUT@', '-D', '@OUTPUT@']
alldocs    = []
# The API reference: Doxyfile.in (hal's) configured per part.
doxygen    = find_program('doxygen', required: false, disabler: true)
dot        = find_program('dot', required: false)
doxyfile_in = files('Doxyfile.in')
doxy_base  = {
    'PROJECT_VERSION': meson.project_version(),
    'PROJECT_PUBLISHER_ID': 'com.embeddedrealityworks',
    'PROJECT_MAINPAGE': '',
    'PROJECT_HAVE_DOT': dot.found() ? 'YES' : 'NO',
    'PROJECT_DOT_PATH': dot.found() ? dot.full_path() : '',
}
foreach part : get_option('middlewares')
    subdir(part)
    if build_docs
        subdir(part / 'docs')
    endif
endforeach
if build_docs
    if not asciidoc.found()
        message('Asciidoctor not found, skipping the manuals.')
    endif
    if not doxygen.found()
        message('Doxygen not found, skipping the API reference.')
    endif
    run_target('docs', command: ['echo', 'Built documentation'], depends: alldocs)
endif

middleware_dep = declare_dependency(dependencies: deps)

if not meson.is_subproject() and get_option('tests') and not meson.is_cross_build()
    subdir('tests')
endif
