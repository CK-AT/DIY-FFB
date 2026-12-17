using System;
using System.Collections.Generic;
using System.Threading.Tasks;
using DiyFfb.InputControllerProtocol;
using Google.Protobuf;

namespace DiyFfb.InputControllers
{
    /// <summary>
    /// One controller's last known config, as persisted in SimHub's common settings.
    /// Plain properties so SimHub's JSON settings serializer can store it.
    /// </summary>
    public class InputControllerBackup
    {
        public string Serial { get; set; }
        public string ProductName { get; set; }
        public uint Pid { get; set; }
        public string FirmwareVersion { get; set; }
        public DateTime SavedUtc { get; set; }
        /// <summary>The encoded InputControllerConfig (protobuf, base64): byte-exact, unlike a JSON round trip.</summary>
        public string ConfigBase64 { get; set; }

        public InputControllerConfig DecodeConfig()
        {
            return InputControllerConfig.Parser.ParseFrom(Convert.FromBase64String(ConfigBase64));
        }
    }

    /// <summary>
    /// The plugin's copy of the last config read from each controller, keyed by USB
    /// serial number (Plan 30 §5.2): restores a factory-reset or replaced board in
    /// one click. The device stays the authority; this is only ever written from
    /// what a device reported, never from UI edits.
    /// </summary>
    public sealed class InputControllerBackupStore
    {
        private readonly object sync = new object();
        private readonly Func<Dictionary<string, InputControllerBackup>> load;
        private readonly Action<Dictionary<string, InputControllerBackup>> save;
        private Dictionary<string, InputControllerBackup> backups;
        private Task saveChain = Task.CompletedTask;

        /// <param name="load">Reads the persisted set (SimHub ReadCommonSettings).</param>
        /// <param name="save">Persists a snapshot (SimHub SaveCommonSettings); called off the caller's thread.</param>
        public InputControllerBackupStore(Func<Dictionary<string, InputControllerBackup>> load,
                                          Action<Dictionary<string, InputControllerBackup>> save)
        {
            this.load = load;
            this.save = save;
        }

        private Dictionary<string, InputControllerBackup> Backups
        {
            get
            {
                if (backups == null)
                {
                    Dictionary<string, InputControllerBackup> loaded = null;
                    try { loaded = load?.Invoke(); } catch (Exception) { }
                    backups = new Dictionary<string, InputControllerBackup>(StringComparer.OrdinalIgnoreCase);
                    if (loaded != null)
                    {
                        foreach (var kv in loaded)
                        {
                            if (kv.Value != null && !string.IsNullOrEmpty(kv.Value.ConfigBase64)) backups[kv.Key] = kv.Value;
                        }
                    }
                }
                return backups;
            }
        }

        public InputControllerBackup Get(string serial)
        {
            if (string.IsNullOrEmpty(serial)) return null;
            lock (sync)
            {
                return Backups.TryGetValue(serial, out var b) ? b : null;
            }
        }

        /// <summary>Records a config a device reported; persists only when it differs from the stored one.</summary>
        public void Record(string serial, InputControllerConfig config, InputControllerInfo info)
        {
            if (string.IsNullOrEmpty(serial) || config == null || info == null) return;
            // Only a config the user made (or the migrated grip calibration). The
            // compiled-in default after a "Clear config" must not replace the backup
            // that's there to undo exactly that. In safe mode get_config returns the
            // stored config that failed: not a backup either.
            if (info.SafeMode) return;
            if (info.ConfigSource != InputControllerConfigSource.Stored
                && info.ConfigSource != InputControllerConfigSource.DefaultMigrated) return;

            string encoded = Convert.ToBase64String(config.ToByteArray());
            Dictionary<string, InputControllerBackup> snapshot;
            lock (sync)
            {
                if (Backups.TryGetValue(serial, out var old) && old.ConfigBase64 == encoded) return;
                Backups[serial] = new InputControllerBackup
                {
                    Serial = serial,
                    ProductName = config.Identity?.ProductName,
                    Pid = config.Identity?.Pid ?? 0,
                    FirmwareVersion = info?.FirmwareVersion,
                    SavedUtc = DateTime.UtcNow,
                    ConfigBase64 = encoded,
                };
                snapshot = new Dictionary<string, InputControllerBackup>(Backups);
                // Ordered: a later snapshot can never be overwritten by an earlier one.
                saveChain = saveChain.ContinueWith(_ =>
                {
                    try { save?.Invoke(snapshot); } catch (Exception) { }
                }, TaskScheduler.Default);
            }
        }
    }
}
