"""Silent Driver Monitoring: the one label and description shared by the device and Galaxy settings."""

KEY = "DmSilentMode"
LABEL = "Silent Driver Monitoring"
DESCRIPTION = ("On: driver monitoring still watches you, but never warns and never locks you out. Off: stock alerts. " +
               "Warnings after 5, 8 and 13 s of distraction with your face in view (5, 15 and 25 s without), and a " +
               "lockout after repeated red alerts.")
# dmonitoringd reads the setting once when it starts (monitoring_settings_for), and it starts with the drive.
APPLIES = "Applies on the next drive."
FULL_DESCRIPTION = DESCRIPTION + " " + APPLIES
