fs = import('fs')

ut_dep = subproject('ut').get_variable('boostut_dep')

foreach part : get_option('middlewares')
    if fs.exists(part + '_test.cpp')
        test(part, executable(part + '_test', part + '_test.cpp',
                              dependencies: [middleware_dep, ut_dep]))
    endif
endforeach

# fat/ against dosfstools, when they are installed.
mkfs_fat = find_program('mkfs.fat', '/usr/sbin/mkfs.fat', '/sbin/mkfs.fat', required: false)
fsck_fat = find_program('fsck.fat', '/usr/sbin/fsck.fat', '/sbin/fsck.fat', required: false)
if 'fat' in get_option('middlewares') and mkfs_fat.found() and fsck_fat.found()
    test('fat_tools',
         executable('fat_tools_test', 'fat_tools_test.cpp', dependencies: [middleware_dep, ut_dep]),
         args: [mkfs_fat, fsck_fat, meson.current_build_dir()],
         timeout: 300)
endif
