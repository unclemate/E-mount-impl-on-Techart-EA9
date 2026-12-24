// Firmware.cs -- the embedded release image.
//
// The firmware carries its own lens presets and its hardware version (the
// camera's aperture dial sets both), so there is no configuration block to
// find and patch: the updater flashes the image exactly as it was built.
// spec.md section 5.

using System;
using System.IO;
using System.Reflection;
using System.Text;

namespace EA9Updater
{
    sealed class Firmware
    {
        // The version START declares to the bootloader (what ea9flash.py
        // --check reports afterwards).  Keep it in step with message 0x07.
        public static readonly byte[] DeclaredVersion = { 2, 11, 0 };

        readonly byte[] image;

        public Firmware(byte[] image)
        {
            this.image = image;
        }

        public static Firmware LoadEmbedded()
        {
            return new Firmware(Resource("firmware.bin"));
        }

        // The release notes in the current language (S.Zh).
        public static string LoadChangelog()
        {
            return Encoding.UTF8.GetString(Resource(S.Zh ? "changelog.zh.txt" : "changelog.txt"));
        }

        // A copy of the image, for the flasher to write.
        public byte[] Image()
        {
            return (byte[])image.Clone();
        }

        public static byte[] Resource(string name)
        {
            using (var s = Assembly.GetExecutingAssembly().GetManifestResourceStream(name)) {
                if (s == null) {
                    throw new InvalidDataException("missing embedded resource: " + name);
                }
                using (var ms = new MemoryStream()) {
                    s.CopyTo(ms);
                    return ms.ToArray();
                }
            }
        }
    }
}
