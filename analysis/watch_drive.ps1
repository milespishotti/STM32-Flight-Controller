$wasThere = $false

while ($true) {
    $isThere = Test-Path "E:\LOG*.CSV"

    if ($isThere -and -not $wasThere) {
        Write-Host "Drive found, running import..."
        matlab -batch "cd('C:\Users\miles\OneDrive\Documents\STM32 Projects\STM32_Flight_Controller\analysis'); import_logs"
        Write-Host "Done."
    }

    $wasThere = $isThere
    Start-Sleep -Seconds 3
}