# Automate uboot Settings

Method 1: From the Linux User Space (Using `fw_setenv`)

If your target embedded device is already booted into Linux, you can manipulate U-Boot variables directly from the terminal using the [U-Boot fw-utils](https://www.google.com/url?sa=i&source=web&rct=j&url=https://developer.toradex.com/linux-bsp/os-development/boot/u-boot-fw-utils/&ved=2ahUKEwjV9Liz4c6XAxWWGksBHZcnIL8Qy_kOegoIAggACAEIDRAC&opi=89978449&cd&psig=AOvVaw1L1nSO54_SnHUj9aJrjTj_&ust=1792797535738000) (`fw_printenv` and `fw_setenv`). [[1](https://developer.toradex.com/linux-bsp/os-development/boot/u-boot-fw-utils/)]

To avoid running commands one by one, you can supply a **batch script**:

- **Configure the tool:** Ensure your `/etc/fw_env.config` file accurately maps to your boot storage offset and environment size.

- **Create a text file** (e.g., `vars.txt`) containing your variables formatted as `key value` (separated by a space):
    
    text
    
    ```
    bootdelay 5
    bootcmd run mmcboot
    custom_var my_value
    ```
    
    Use code with caution.
    

- **Apply the script** in a single execution: [[1](https://www.reddit.com/r/embeddedlinux/comments/mhjo0q/how_to_change_environment_variables_at_run_time/), [2](https://elinux.org/U-boot_environment_variables_in_linux), [3](https://developer.toradex.com/linux-bsp/os-development/boot/u-boot-fw-utils/)]
    
    bash
    
    ```
    fw_setenv --script vars.txt
    ```
    
    Use code with caution.
    

_Note: The modifications are written directly to persistent storage, but a reboot is required for U-Boot to read and apply them._ [[1](https://developer.toradex.com/linux-bsp/os-development/boot/u-boot-fw-utils/)]

---

Method 2: Offline / Pre-boot Image Generation (Using `mkenvimage`)

If you are automating a factory flashing process or creating a firmware image on a host development PC, you can generate a raw binary blob of the U-Boot environment and flash it directly to the target storage. [[1](https://bootlin.com/blog/mkenvimage-uboot-binary-env-generator/)]

- **Create a text file** (e.g., `uboot-env.txt`) with your desired variables formatted as `key=value`: [[1](https://bootlin.com/blog/mkenvimage-uboot-binary-env-generator/)]
    
    text
    
    ```
    bootdelay=3
    baudrate=115200
    ```
    
    Use code with caution.
    

- **Compile the binary blob** using `mkenvimage` (included in the `uboot-tools` package on most Linux distributions):
    
    bash
    
    ```
    mkenvimage -s 0x4000 -o uboot-env.bin uboot-env.txt
    ```
    
    Use code with caution.
    
    _(Replace `0x4000` with the precise environment size configured in your U-Boot build)._ [[1](https://linux-sunxi.org/U-Boot/Tools), [2](https://bootlin.com/blog/mkenvimage-uboot-binary-env-generator/)]

- **Flash the binary** directly to the designated environment sector on your SD card, eMMC partition, or SPI Flash using `dd` or your preferred flashing tool. [[1](https://bootlin.com/blog/mkenvimage-uboot-binary-env-generator/), [2](https://adaptivesupport.amd.com/s/question/0D52E00006iHtSbSAK/what-is-the-proper-way-to-set-uboot-default-environment-variables-at-compile-time?language=en_US)]

---

Method 3: Using a Boot Script File (`boot.scr`)

Many modern U-Boot configurations are set up to scan the boot partition of an SD card or USB drive for a script file called `boot.scr`. You can use this to execute batch commands automatically on boot. [[1](https://linux-sunxi.org/U-Boot/Tools), [2](https://www.reddit.com/r/embeddedlinux/comments/mhjo0q/how_to_change_environment_variables_at_run_time/)]

- **Write a standard U-Boot command file** (e.g., `boot.cmd`):
    
    text
    
    ```
    setenv bootdelay 2
    setenv serverip 192.168.1.100
    saveenv
    ```
    
    Use code with caution.
    

- **Compile it into an image script** using `mkimage`:
    
    bash
    
    ```
    mkimage -A arm -O linux -T script -C none -a 0 -e 0 -n "Env Update Script" -d boot.cmd boot.scr
    ```
    
    Use code with caution.
    

- Place `boot.scr` into the root directory of your boot partition. U-Boot will execute it automatically, update the parameters, and save them. [[1](https://linux-sunxi.org/U-Boot/Tools), [2](https://www.reddit.com/r/embeddedlinux/comments/mhjo0q/how_to_change_environment_variables_at_run_time/)]

---

Would you like help figuring out your storage partition configurations for **`fw_env.config`**, or do you need assistance generating a **`boot.scr`** script for a specific board architecture?