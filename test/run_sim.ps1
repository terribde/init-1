# From the project root: powershell -File test/run_sim.ps1
$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '..')
try {
    $out = '.pio/host_sim'
    New-Item -ItemType Directory -Path $out -Force | Out-Null
    function Invoke-SimCommand {
        param([string]$Program)
        & $Program @args
        if ($LASTEXITCODE -ne 0) { throw "Failed ($LASTEXITCODE) $Program $args" }
    }

    $common = @('-Wall', '-Wextra', '-Werror', '-Iinclude')
    $cpp = $common + @('-std=c++11', '-Itest/gyro_sim')
    Invoke-SimCommand gcc @common -std=c11 -c src/lane_control.c -o "$out/lane.o"
    Invoke-SimCommand gcc @common -std=c11 test/test_lane_control.c "$out/lane.o" -o "$out/lane.exe"
    Invoke-SimCommand "$out/lane.exe"
    Invoke-SimCommand g++ @cpp src/mpu6500.cpp src/turn_control.cpp src/wall_control.cpp test/race_sim.cpp "$out/lane.o" -o "$out/race.exe"
    foreach ($case in 'full','inverted','wrap','init_failure','front_loss','side_loss','steer',
        'wall_levels','wall_opening','wall_conflict','wall_approach',
        'false_near','clearance','short_echo','long_corridor','ping_abort','recover','retry_failure','retry_abort',
        'stale','reverse','slow_turn','stalled','coast','search_timeout','park_abort','calibration_motion',
        'calibration_abort','brake_gap','recover_at_target','overshoot','right_overshoot',
        'correct_abort','entry_left','entry_right','entry_open','entry_inconsistent') {
        Invoke-SimCommand "$out/race.exe" $case
    }

    Invoke-SimCommand g++ @cpp src/mpu6500.cpp test/gyro_sim/imu_only_sim.cpp -o "$out/imu.exe"
    Invoke-SimCommand "$out/imu.exe"
    Invoke-SimCommand g++ @cpp -Iexperimental src/gyro_test/main.cpp src/mpu6500.cpp experimental/heading_control.cpp test/gyro_sim/sim.cpp -o "$out/gyro.exe"
    foreach ($case in 'straight','init_retry','calibration_retry','recover_short','recover_bus',
        'recover_timeout','retry_abort','flapping','left','right','inverted','wrong_id','moving',
        'tilted','disconnect','data_nack','bus_error','tx_timeout','rx_timeout','short_read',
        'stale','spin','abort') {
        Invoke-SimCommand "$out/gyro.exe" $case
    }
} finally {
    Pop-Location
}
