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
foreach part : get_option('middlewares')
    subdir(part)
endforeach

middleware_dep = declare_dependency(dependencies: deps)

if not meson.is_subproject()
    if get_option('tests') and not meson.is_cross_build()
        subdir('tests')
    endif
    if get_option('docs')
        subdir('docs')
    endif
endif
