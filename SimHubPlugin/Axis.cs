using ProtbufTest;
using System;
using System.ComponentModel;
using System.Diagnostics;
using System.Threading;
using System.Threading.Tasks;
using System.Windows;
using System.Windows.Threading;

namespace DiyFfb
{
    public class Axis : INotifyPropertyChanged
    {
        public event PropertyChangedEventHandler PropertyChanged;
        public delegate void OnlineStateChangedEventHandler(AxisID axis_id, bool new_online_state);
        public event OnlineStateChangedEventHandler OnlineStateChanged;
        // Online detection: every message from the axis refreshes _lastSeenTicks (cheap,
        // any thread). The UI's timeout timer calls CheckOnlineTimeout() to drop axes
        // that have been silent for longer than OnlineTimeout. Online/offline
        // transitions (and their events) always run on the UI dispatcher.
        public static readonly TimeSpan OnlineTimeout = TimeSpan.FromSeconds(1);
        private static readonly long OnlineTimeoutTicks = (long)(Stopwatch.Frequency * OnlineTimeout.TotalSeconds);
        private readonly Dispatcher _dispatcher;
        private long _lastSeenTicks;
        private int _onlineTransitionQueued;
        public AxisConfig Config { get; set; }
        public bool HasAxisConfig { get; set; }
        private AxisID _axisID;
        private string _axisName;
        private volatile ProtobufSerial<Message> _serial_channel;
        public ProtobufSerial<Message> SerialChannel
        {
            get
            {
                return _serial_channel;
            }
            set
            {
                _serial_channel = value;
                if (value != null)
                {
                    MarkSeen();
                }
            }
        }
        private volatile bool isOnline;
        public bool IsOnline
        {
            get { return isOnline; }
            set
            {
                if (value)
                {
                    // Arms the timeout: stays online for OnlineTimeout unless refreshed.
                    Volatile.Write(ref _lastSeenTicks, Stopwatch.GetTimestamp());
                }
                if (isOnline != value)
                {
                    isOnline = value;
                    PropertyChanged?.Invoke(this,
                        new PropertyChangedEventArgs(nameof(IsOnline)));
                    OnlineStateChanged?.Invoke(_axisID, isOnline);
                    if (value)
                    {
                        Random random = new Random();
                        Task.Delay(400 + random.Next(0, 20) * 10).ContinueWith(t => RequestAxisConfig());
                        Task.Delay(800 + random.Next(0, 20) * 10).ContinueWith(t => RequestFunctionConfig());
                        Task.Delay(1200 + random.Next(0, 20) * 10).ContinueWith(t => RequestActiveFunction());
                    }
                }
                if (!value)
                {
                    _serial_channel = null;
                }
            }
        }

        /// <summary>
        /// Records that the axis was heard from. Safe on any thread and allocation-free
        /// while the axis is already online; an offline->online transition is marshalled
        /// to the UI dispatcher.
        /// </summary>
        private void MarkSeen()
        {
            Volatile.Write(ref _lastSeenTicks, Stopwatch.GetTimestamp());
            if (isOnline)
            {
                return;
            }
            if (_dispatcher == null || _dispatcher.CheckAccess())
            {
                IsOnline = true;
                return;
            }
            if (Interlocked.CompareExchange(ref _onlineTransitionQueued, 1, 0) == 0)
            {
                _dispatcher.BeginInvoke(new Action(() =>
                {
                    Volatile.Write(ref _onlineTransitionQueued, 0);
                    if (!isOnline && !IsTimedOut(Stopwatch.GetTimestamp()))
                    {
                        IsOnline = true;
                    }
                }));
            }
        }

        private bool IsTimedOut(long now_ticks)
        {
            return now_ticks - Volatile.Read(ref _lastSeenTicks) > OnlineTimeoutTicks;
        }

        /// <summary>
        /// Called periodically on the UI thread; takes the axis offline once it has
        /// been silent for longer than OnlineTimeout.
        /// </summary>
        public void CheckOnlineTimeout(long now_ticks)
        {
            if (isOnline && IsTimedOut(now_ticks))
            {
                IsOnline = false;
            }
        }

        public bool SelectedToStore { get; set; }
        public bool SelectedToLoad { get; set; }
        public bool SelectableToLoad { get; set; }
        public AxisID ID { get { return _axisID; } }
        public string Name { get { return _axisName; } }
        public Func<AxisID, AxisRequestType, Message, bool> RequestDispatcher { get; set; }

        public KinematicParameters KinematicParameters
        {
            get
            {
                return Config.KinematicParameters;
            }
        }

        /// <param name="dispatcher">UI dispatcher that online-state changes are raised on.</param>
        public Axis(AxisID axis_id, Dispatcher dispatcher = null)
        {
            _dispatcher = dispatcher;
            _axisID = axis_id;
            _axisName = String.Format("Axis {0}", (int)ID);
        }

        public void RequestAxisConfig()
        {
            if (IsOnline)
            {
                if (RequestDispatcher != null)
                {
                    RequestDispatcher(ID, AxisRequestType.AxisConfig, null);
                    return;
                }
                Message msg = new Message();
                msg.AxisAction = new AxisAction();
                msg.AxisAction.AxisId = ID;
                msg.AxisAction.ReturnAxisConfig = true;
                _serial_channel.WriteMessage(msg);
            }
        }

        public void RequestFunctionConfig()
        {
            if (IsOnline)
            {
                if (RequestDispatcher != null)
                {
                    RequestDispatcher(ID, AxisRequestType.FunctionConfig, null);
                    return;
                }
                Message msg = new Message();
                msg.AxisAction = new AxisAction();
                msg.AxisAction.AxisId = ID;
                msg.AxisAction.ReturnFunctionConfig = true;
                _serial_channel.WriteMessage(msg);
            }
        }

        public void RequestActiveFunction()
        {
            if (IsOnline)
            {
                if (RequestDispatcher != null)
                {
                    RequestDispatcher(ID, AxisRequestType.ActiveFunction, null);
                    return;
                }
                Message msg = new Message();
                msg.AxisAction = new AxisAction();
                msg.AxisAction.AxisId = ID;
                msg.AxisAction.ReturnActiveFunction = true;
                _serial_channel.WriteMessage(msg);
            }
        }

        public void UploadConfig(bool store)
        {
            if (IsOnline)
            {
                AxisConfig configToSend = Config.Clone();
                configToSend.Store = store;
                Message msg = new Message { AxisConfig = configToSend };
                if (RequestDispatcher != null)
                {
                    RequestDispatcher(ID, AxisRequestType.AxisConfigUpload, msg);
                    return;
                }
                _serial_channel.WriteMessage(msg);
            }
        }

    }
}
