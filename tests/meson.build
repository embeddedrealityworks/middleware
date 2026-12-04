fs = import('fs')

ut_dep = subproject('ut').get_variable('boostut_dep')

foreach part : get_option('middlewares')
    if fs.exists(part + '_test.cpp')
        test(part, executable(part + '_test', part + '_test.cpp',
                              dependencies: [middleware_dep, ut_dep]))
    endif
endforeach
