project('middleware',
  ['cpp'],
  version : '0.0.1',
  default_options : [
    'cpp_std=c++23',
    'default_library=static',
    'cpp_eh=none',
    'cpp_rtti=false',
    'optimization=s',
    'warning_level=3',
    'debug=false',
    'strip=true',
    ],
  meson_version: '>1.12',
  )

deps = []
foreach mdir : get_option('middlewares')
  subdir(mdir)
endforeach

middleware_dep = declare_dependency(
  dependencies: deps
  )
