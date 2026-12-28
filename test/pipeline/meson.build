# SPDX-License-Identifier: CC0-1.0

pipeline_tests = [
    {'name': 'duplicate_camera_id', 'sources': ['duplicate_camera_id.cpp']},
]

if pipelines.contains('simple')
    pipeline_tests += [
        {'name': 'simple-streams', 'sources': ['simple-streams.cpp']},
        {'name': 'raw-stats', 'sources': ['raw-stats.cpp']},
        {'name': 'mtk-stats', 'sources': ['mtk-stats.cpp']},
        {'name': 'ov16885-pdaf', 'sources': ['ov16885-pdaf.cpp']},
    ]
    if enabled_ipa_names.contains('softisp')
        pipeline_tests += [{'name': 'mtk-dip', 'sources': ['mtk-dip.cpp']}]
    endif
endif

foreach test : pipeline_tests
    exe = executable(test['name'], test['sources'],
                     dependencies : libcamera_private,
                     link_with : test_libraries,
                     include_directories : test_includes_internal)

    test(test['name'], exe, suite : 'pipeline', is_parallel : true)
endforeach

if pipelines.contains('simple')
    af = executable('contrast-af', 'contrast-af.cpp',
                    '../../src/libcamera/pipeline/simple/contrast_af.cpp',
                    include_directories : '../../src/libcamera/pipeline/simple')
    test('contrast-af', af, suite : 'pipeline')
endif
