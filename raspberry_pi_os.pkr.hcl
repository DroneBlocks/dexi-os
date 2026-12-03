variable "target" {
  description = "Build target: cm5, ark_cm4, ark_cm5, or pi5"
  type        = string

  validation {
    condition     = contains(["cm5", "ark_cm4", "ark_cm5", "pi5"], var.target)
    error_message = "Target must be one of: cm5, ark_cm4, ark_cm5, pi5."
  }
}

variable "profile" {
  description = "full (default), or lite: camera via MediaMTX, LED, GCS and ROS 2 only"
  type        = string
  default     = "full"

  validation {
    condition     = contains(["full", "lite"], var.profile)
    error_message = "Profile must be full or lite."
  }
}

variable "bringup_ref" {
  description = "Git ref of dexi_bringup to clone into the image"
  type        = string
  # Release branches default to their own ref so a build from this branch
  # cannot silently pick up dexi_bringup main.
  default     = "rc/v0.25"
}

source "arm" "raspberry_pi_os" {
  file_urls             = ["file:///build/base_images/bookwork_jazzy_docker_shrinked.img.gz.xz"]
  file_checksum_type    = "none"
  file_target_extension = "xz"
  file_unarchive_cmd    = ["xz", "--decompress", "$ARCHIVE_PATH"]
  image_build_method    = "resize"
  image_path            = "dexi_raspberry_pi_os_${var.target}.img"
  image_size            = "30G"
  image_type            = "dos"
  image_partitions {
    name         = "boot"
    type         = "c"
    start_sector = "8192"
    filesystem   = "fat"
    size         = "256M"
    mountpoint   = "/boot"
  }
  image_partitions {
    name         = "root"
    type         = "83"
    start_sector = "532480"
    filesystem   = "ext4"
    size         = "0"
    mountpoint   = "/"
  }
  image_chroot_env             = ["PATH=/usr/local/bin:/usr/local/sbin:/usr/bin:/usr/sbin:/bin:/sbin"]
  qemu_binary_source_path      = "/usr/bin/qemu-aarch64-static"
  qemu_binary_destination_path = "/usr/bin/qemu-aarch64-static"
}

build {
  sources = ["source.arm.raspberry_pi_os"]
  provisioner "file" {
    source      = "resources_raspberry_pi_os"
    destination = "/tmp/resources"
  }
  provisioner "shell" {
    script           = "resources_raspberry_pi_os/provision.sh"
    environment_vars = ["TARGET=${var.target}", "BRINGUP_REF=${var.bringup_ref}", "PROFILE=${var.profile}"]
  }
}
