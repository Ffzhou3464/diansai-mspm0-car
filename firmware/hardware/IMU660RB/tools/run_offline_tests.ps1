$ErrorActionPreference = 'Stop'
$base = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$project = (Resolve-Path (Join-Path $base '..\..')).Path
$tests = @(
    @{Name='calibration'; Defines=@('IMU_CAL_PROTOCOL_TEST','IMU660RB_HOST_TEST'); Sources=@('imu660rb.c','imu660rb_calibration_protocol.c','tests/test_calibration.c')},
    @{Name='queue'; Defines=@('IMU_CAL_PROTOCOL_TEST'); Sources=@('imu660rb_uart_tx_queue.c','tests/test_uart_tx_queue.c')},
    @{Name='motor-store'; Defines=@('MOTOR_STORE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor_store.c'),(Join-Path $project 'hardware/tests/test_motor_store.c'))},
    @{Name='motor-protocol-input'; Defines=@('MOTOR_PROTOCOL_HOST_TEST','MOTOR_STORE_HOST_TEST'); Sources=@((Join-Path $project 'motor_test_protocol.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/motor_store.c'),(Join-Path $project 'hardware/tests/test_motor_protocol_input.c'))},
    @{Name='motor-heading'; Defines=@('MOTOR_HEADING_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_heading.c'))},
    @{Name='motor-dz-probe'; Defines=@('MOTOR_DZ_PROBE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_dz_probe.c'))},
    @{Name='motor-step-id'; Defines=@('MOTOR_STEP_ID_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_step_id.c'))},
    @{Name='motor-turn-probe'; Defines=@('MOTOR_TURN_PROBE_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motor.c'),(Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motor_turn_probe.c'))},
    @{Name='line-track'; Defines=@('LINE_TRACK_HOST_TEST'); Sources=@((Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_line_track.c'))},
    @{Name='encoder'; Defines=@('ENCODER_HOST_TEST'); Sources=@((Join-Path $project 'hardware/encoder.c'),(Join-Path $project 'hardware/tests/test_encoder.c'))},
    @{Name='motion'; Defines=@('MOTION_HOST_TEST'); Sources=@((Join-Path $project 'hardware/motion.c'),(Join-Path $project 'hardware/line_track.c'),(Join-Path $project 'hardware/tests/test_motion.c'))}
)
foreach ($test in $tests) {
    $args = @('-std=c11','-Wall','-Wextra','-Wshadow','-Werror','-I',$base,'-I',$project,'-I',(Join-Path $project 'hardware/tests'))
    foreach ($define in $test.Defines) { $args += "-D$define" }
    foreach ($source in $test.Sources) {
        if ([System.IO.Path]::IsPathRooted($source)) { $args += $source }
        else { $args += (Join-Path $base $source) }
    }
    $exe = Join-Path $env:TEMP ('mspm0_dmx_' + $test.Name + '_test.exe')
    & gcc @args -lm -o $exe
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $($test.Name)" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Test failed: $($test.Name)" }
}
