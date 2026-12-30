## Why Root SSH Logins Fail by Default

You cannot SSH into the target using the `root` username for two primary reasons:

1. The SSH Daemon Blocks Root Passwords: Modern SSH servers (like OpenSSH) default to `PermitRootLogin prohibit-password`. This completely ignores password authentication for the root user, requiring SSH keys instead.
2. The Root Account is Locked: Embedded environments or modern distributions leave the root password string blank or set to an invalid character (`!` or `*`) in `/etc/shadow`. No typed input can match this, making standard password authentication impossible.

Because of this, tools like `ssh-copy-id` fail because they depend on an initial password login to push your key.

---

## Solutions to Enable Root SSH Access

Choose the method that matches how you are currently communicating with your drone.

## Method 1: Via Serial/UART Console Connection (Recommended)

If you have a physical serial debug cable connected to the drone (using `picocom`, `minicom`, or `screen`), you can bypass the network security restrictions entirely.

1. On your local development machine, print out your public SSH key:
    
    ```bash
    cat ~/.ssh/id_ed25519.pub
    ```
    
2. Copy the entire resulting output line (e.g., `ssh-ed25519 AAAAC3NzaC... zkmike@Tardis-home`).
3. Switch over to your serial console window connected to the drone (where you are already logged in as root).
4. Run the following block to manually write your key and enforce strict permissions:
    
    ```bash
    mkdir -p /root/.ssh
    chmod 700 /root/.ssh
    echo "PASTE_YOUR_COPIED_KEY_STRING_HERE" | sudo tee /root/.ssh/authorized_keys > /dev/null
    chmod 600 /root/.ssh/authorized_keys
    ```
    
5. Try to SSH normally from your host terminal without a password:
    
    ```bash
    ssh root@10.42.0.1
    ```
    

---

## Method 2: Via a Secondary Sudo-Enabled User (If Available)

If your image already includes a standard user account (like `user` or `developer`) that you can access via SSH and has `sudo` rights:

1. SSH into the drone using that account:
    
    ```bash
    ssh your_user@10.42.0.1
    ```
    
2. Force a temporary password for the root account:
    
    ```bash
    sudo passwd root
    ```
    
3. Type a strong temporary password.
4. Disconnect from the drone back to your host terminal:
    
    ```bash
    exit
    ```
    
5. Run your original command to push your SSH key safely over the network using the password you just set:
    
    ```bash
    ssh-copy-id root@10.42.0.1
    ```
    
6. _(Optional but Highly Recommended)_ Once verified, lock the root password back up on the drone for maximum device security:
    
    ```bash
    ssh root@10.42.0.1 "passwd -l root"
    ```
    

---

## Method 3: The Permanent Fix via Yocto (BitBake Configuration)

If you want future root filesystems flashed onto this platform to allow immediate root access automatically without manual setup, modify your Yocto configuration.

1. Open your Yocto build configuration file (typically `conf/local.conf` or your custom image recipe).
2. Append the following lines to inject development access flags into the image building pipeline:
    
    ```bitbake
    IMAGE_FEATURES += "ssh-server-openssh"
    EXTRA_IMAGE_FEATURES += "debug-tweaks"
    ```
    
    _Note: The `"debug-tweaks"` feature strips the root password check and alters OpenSSH configurations during compilation so that root login is allowed out-of-the-box for convenient engineering environments._

---

Which method did you end up using to get in, and are you interested in restricting permissions further for security now that it works?