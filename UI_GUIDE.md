# User Interface Guide

This guide explains how to navigate and use the user interface of the Differential Pressure Datalogger. The UI is controlled using a single rotary encoder with a built-in push-button.

## Controls

*   **Rotate Clockwise (CW)**: Navigates **down** in menus or cycles forward through pages.
*   **Rotate Counter-Clockwise (CCW)**: Navigates **up** in menus or cycles backward through pages.
*   **Short Press**:
    *   In a menu, it **selects** the highlighted item. This may enter a submenu, trigger an action, or show an information page.
    *   On an information page (like "About" or "Sensor Data"), it **returns to the main menu**.
*   **Long Press (Hold for ~1 second)**: From any menu screen, it acts as a "home" button, immediately returning you to the **Sensor Data screen**.

## Status Icons

The top-right corner of the screen displays persistent icons that provide at-a-glance information about the device's status.

| Status | Description | Simulated OLED View |
| :--- | :--- | :---: |
| **Battery** | Shows the current battery charge level (fill level = remaining charge). | <img src="images/ui/ui_main_menu.png" alt="Battery Status Icon" width="260"/> |
| **Charging** | Connected to USB power: a lightning bolt appears **inside** the battery icon. | <img src="images/ui/ui_status_charging.png" alt="Charging Status Icon" width="260"/> |
| **SD / Sensor Error (`!!`)** | SD write failure or sensor read/init error. Persists until resolved. | <img src="images/ui/ui_status_error.png" alt="Error Status Icon" width="260"/> |
| **USB Drive Mounted** | Connected to a PC as a USB Mass Storage device (logging suspended; other status icons hidden). | <img src="images/ui/ui_status_usb.png" alt="USB Connected Icon" width="260"/> |
| **Paused (`P`)** | Data logging is paused via **Sampling Mode** (no SD writes, no auto deep sleep). | <img src="images/ui/ui_status_paused.png" alt="Paused Status Icon" width="260"/> |
| **High-Frequency (`>>`)** | High-Frequency mode enabled (shorter logging and sleep intervals). | <img src="images/ui/ui_status_hf.png" alt="High Frequency Icon" width="260"/> |

## Main Screens

### Sensor Data Screen (Home)

This is the default screen shown on startup. It is composed of two pages that you can cycle through by **rotating the encoder**. A **short press** on the button will take you to the Main Menu.

#### Page 1: Sensor Readings

Shows the current CET date/time, temperature (`C°`), atmospheric pressure (`kPa`), and differential pressure (`Pa`) with dedicated icons.

<img src="images/ui/ui_sensor_page1.png" alt="Sensor Data Page 1" width="340"/>

#### Page 2: System Information

Displays persistent awake uptime (`D:HH:MM:SS`), last SD write attempt, last successful SD write, and battery voltage/percentage.

<img src="images/ui/ui_sensor_page2.png" alt="Sensor Data Page 2" width="340"/>

### View Config Screen

Displays the current configuration parameters loaded from `config.ini`. Rotate the encoder to scroll through pages.

<img src="images/ui/ui_view_config.png" alt="View Config Screen" width="340"/>

## Menu System

A short press on the button from the main data screen enters the menu system.

### Main Menu

<img src="images/ui/ui_main_menu.png" alt="Main Menu" width="340"/>

*   **Sensor data**: Returns to the main data display screen.
*   **Sampling Mode**: Enters a submenu to control data logging behavior (`High Frequency`, `Normal`, `Paused`). These modes persist through deep sleep cycles and reset to `Normal` on a full reboot.
*   **Web Server**: Starts the Wi-Fi web server to download/preview/delete log files, pausing logging and disabling sleep.
*   **Options**: Enters the `Options` submenu for RTC, File System, and Config viewer.
*   **About**: Displays a QR code, repository URL, and firmware build info.

### Sampling Mode Submenu

<img src="images/ui/ui_sampling_mode.png" alt="Sampling Mode Submenu" width="340"/>

### Web Server Page

When you start the web server from the menu, the device connects to your Wi-Fi and displays a scannable QR code (rotate the encoder to toggle the text URL view).

<img src="images/ui/ui_web_server_qr.png" alt="Web Server QR Code" width="340"/>

*   **Download**: Save a CSV file to your device.
*   **Delete**: Permanently remove a file from the SD card.
*   **Preview**: View CSV file contents directly in your browser in fast, mobile-friendly chunks with a sticky header and "Load More" / "Load All" controls.

### Options Menu

<img src="images/ui/ui_options_menu.png" alt="Options Menu" width="340"/>

*   **Real Time Clock**: Enters a submenu for time-related actions.
*   **File System**: Enters a submenu for SD card actions.
*   **View Config**: Shows the configuration viewer page.
*   **Back**: Returns to the Main Menu.

### Real Time Clock Submenu

<img src="images/ui/ui_rtc_menu.png" alt="Real Time Clock Submenu" width="340"/>

*   **Sync RTC w/ NTP**: Connects to Wi-Fi (using credentials from `config.ini`) and synchronizes the DS3231 RTC with an NTP server.
*   **Build ts to RTC**: Sets the DS3231 RTC to the firmware compilation timestamp (confirmation screen appears).

### File System Submenu

<img src="images/ui/ui_fs_menu.png" alt="File System Submenu" width="340"/>

*   **Stats**: Displays SD card statistics (free space and file count).
*   **Format SD Card**: **(Warning!)** Enters a confirmation screen to format the SD card, erasing all data.

### About Page

Selecting "About" from the Main Menu displays a QR code pointing to the project repository (rotate the encoder to view the text URL and firmware build date/time).

<img src="images/ui/ui_about_qr.png" alt="About Page QR Code" width="340"/>
