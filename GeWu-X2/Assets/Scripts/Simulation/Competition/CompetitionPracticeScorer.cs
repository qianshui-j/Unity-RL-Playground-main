using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;
using X02.Robotics.ROS2ZenohConnector;
using RosMessageTypes.Std;

namespace NavigationSimulation
{
    /// <summary>Produces a single-round practice score from auditable rule events.</summary>
    public sealed class CompetitionPracticeScorer : MonoBehaviour
    {
        public const string RuleVersion = "eldercare-trial-2026-raw-105";

        public string eventTopic = "/eldercare/competition/events";
        public string scoreTopic = "/eldercare/competition/score";

        [Serializable]
        sealed class IncomingEvent
        {
            public uint episode_id;
            public string event_id;
            public string rule_id;
            public string detail;
            public bool terminate;
        }

        sealed class ScoreEntry
        {
            public string RuleId;
            public int Points;
            public float Elapsed;
            public string Source;
            public string Detail;
        }

        static readonly Dictionary<string, int> RulePoints = new Dictionary<string, int>
        {
            { "wake_reply", 5 },
            { "wake_timeout", -5 },
            { "command_reply", 5 },
            { "ordered_steps", 15 },
            { "path_and_arrival", 15 },
            { "obstacle_marked", 5 },
            { "obstacle_avoided", 5 },
            { "table_marked", 5 },
            { "target_contact", 5 },
            { "target_picked", 10 },
            { "returned_home", 5 },
            { "target_placed", 10 },
            { "obstacle_collision", -10 },
            { "target_slipped", -10 },
            { "target_tipped", -10 },
            { "wrong_target_lifted", -10 },
            { "command_reply_timeout", -5 },
            { "operation_inactive", -10 },
            { "actuator_stall", -10 },
            { "workflow_failure", -10 },
            { "robot_stuck", -10 },
            { "forbidden_area", -10 },
            { "unsafe_command", -10 }
        };

        readonly List<ScoreEntry> entries = new List<ScoreEntry>();
        readonly HashSet<string> awardedRules = new HashSet<string>();
        readonly HashSet<string> eventIds = new HashSet<string>();
        ROSConnection ros;
        CompetitionRuntimeController runtime;
        uint episodeId;
        float startedAt;
        float completedElapsed;
        bool pathVisualized;
        bool workAreaReached;
        float wakeDetectedAt = -1f;
        float commandReceivedAt = -1f;
        bool wakeTimedOut;
        float lastActivityAt;
        float nextPublishAt;

        public bool Active { get; private set; }
        public bool OfficialMode { get; private set; }
        public int Total { get; private set; }
        public float ElapsedSeconds => Active
            ? (!OfficialMode && runtime != null ? runtime.ElapsedTimeSeconds
                : Mathf.Max(0f, Time.realtimeSinceStartup - startedAt))
            : completedElapsed;

        void Awake()
        {
            runtime = GetComponent<CompetitionRuntimeController>();
        }

        void Start()
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<StringMsg>(scoreTopic, 1);
            ros.Subscribe<StringMsg>(eventTopic, ReceiveEvent);
            Publish();
        }

        void Update()
        {
            if (Time.realtimeSinceStartup >= nextPublishAt)
            {
                nextPublishAt = Time.realtimeSinceStartup + 0.5f;
                Publish();
            }
            if (!Active)
                return;
            float elapsed = ElapsedSeconds;
            if (!wakeTimedOut && wakeDetectedAt >= 0f && elapsed - wakeDetectedAt > 10f &&
                !awardedRules.Contains("wake_reply"))
            {
                wakeTimedOut = true;
                Add("wake_timeout", RulePoints["wake_timeout"], "unity",
                    "no wake reply within 10 seconds");
                Publish();
            }
            if (commandReceivedAt >= 0f && elapsed - commandReceivedAt > 10f &&
                !awardedRules.Contains("command_reply"))
                runtime?.RecordJudgeViolation(
                    "command_reply_timeout", "no task-command reply within 10 seconds");
            else if (OfficialMode && commandReceivedAt >= 0f &&
                elapsed - lastActivityAt > 15f)
                runtime?.RecordJudgeViolation(
                    "operation_inactive", "robot stopped operating for 15 seconds");
        }

        public void Begin(uint currentEpisode, bool officialMode = false)
        {
            episodeId = currentEpisode;
            entries.Clear();
            awardedRules.Clear();
            eventIds.Clear();
            Total = 0;
            completedElapsed = 0f;
            pathVisualized = false;
            workAreaReached = false;
            wakeDetectedAt = -1f;
            commandReceivedAt = -1f;
            wakeTimedOut = false;
            lastActivityAt = 0f;
            startedAt = Time.realtimeSinceStartup;
            Active = true;
            OfficialMode = officialMode;
            Publish();
        }

        public void Reset(uint currentEpisode)
        {
            episodeId = currentEpisode;
            entries.Clear();
            awardedRules.Clear();
            eventIds.Clear();
            Total = 0;
            completedElapsed = 0f;
            pathVisualized = false;
            workAreaReached = false;
            wakeDetectedAt = -1f;
            commandReceivedAt = -1f;
            wakeTimedOut = false;
            lastActivityAt = 0f;
            Active = false;
            OfficialMode = false;
            Publish();
        }

        public void Complete()
        {
            if (!Active)
                return;
            completedElapsed = ElapsedSeconds;
            Active = false;
            int timePoints = completedElapsed <= 60f ? 20 :
                completedElapsed <= 120f ? 15 : completedElapsed <= 180f ? 10 : 0;
            if (timePoints > 0)
                Add("completion_time", timePoints, "unity", $"completed in {completedElapsed:F3}s");
            Publish();
        }

        public void Stop()
        {
            if (!Active)
                return;
            completedElapsed = ElapsedSeconds;
            Active = false;
            Publish();
        }

        public bool Record(string ruleId, string source, string detail, string eventId = null)
        {
            if (!Active || string.IsNullOrWhiteSpace(ruleId))
                return false;
            if (!string.IsNullOrEmpty(eventId) && !eventIds.Add(eventId))
                return false;
            ObserveActivity();
            if (ruleId == "wake_detected")
            {
                if (wakeDetectedAt < 0f) wakeDetectedAt = ElapsedSeconds;
                return true;
            }
            if (ruleId == "task_command_received")
            {
                if (commandReceivedAt < 0f) commandReceivedAt = ElapsedSeconds;
                return true;
            }
            if (ruleId == "path_visualized" || ruleId == "work_area_arrived")
            {
                pathVisualized |= ruleId == "path_visualized";
                workAreaReached |= ruleId == "work_area_arrived";
                if (!pathVisualized || !workAreaReached || awardedRules.Contains("path_and_arrival"))
                    return true;
                Add("path_and_arrival", RulePoints["path_and_arrival"], "combined",
                    "contestant path was displayed and the robot reached the work area");
                Publish();
                return true;
            }
            if (!RulePoints.TryGetValue(ruleId, out int points) || awardedRules.Contains(ruleId))
                return false;
            Add(ruleId, points, source, detail);
            Publish();
            return true;
        }

        public void ObserveActivity()
        {
            if (Active)
                lastActivityAt = ElapsedSeconds;
        }

        void Add(string ruleId, int points, string source, string detail)
        {
            awardedRules.Add(ruleId);
            entries.Add(new ScoreEntry
            {
                RuleId = ruleId,
                Points = points,
                Elapsed = ElapsedSeconds,
                Source = source ?? string.Empty,
                Detail = detail ?? string.Empty
            });
            Total += points;
        }

        void ReceiveEvent(StringMsg message)
        {
            if (!Active || message == null || string.IsNullOrWhiteSpace(message.data))
                return;
            IncomingEvent incoming;
            try
            {
                incoming = JsonUtility.FromJson<IncomingEvent>(message.data);
            }
            catch (ArgumentException)
            {
                return;
            }
            if (incoming == null || incoming.episode_id != episodeId)
                return;
            Record(incoming.rule_id, "contestant", incoming.detail, incoming.event_id);
            if (incoming.terminate && runtime != null)
                runtime.Fail($"practice rule terminated: {incoming.rule_id}");
        }

        public void Publish()
        {
            if (ros == null)
                return;
            StringBuilder json = new StringBuilder();
            json.Append("{\"rule_version\":\"").Append(RuleVersion)
                .Append("\",\"raw_max_points\":105,")
                .Append("\"episode_id\":").Append(episodeId)
                .Append(",\"active\":").Append(Active ? "true" : "false")
                .Append(",\"rule_practice_mode\":").Append(OfficialMode ? "true" : "false")
                .Append(",\"elapsed_sec\":")
                .Append(ElapsedSeconds.ToString("0.000", CultureInfo.InvariantCulture))
                .Append(",\"total\":").Append(Total).Append(",\"entries\":[");
            for (int i = 0; i < entries.Count; i++)
            {
                ScoreEntry entry = entries[i];
                if (i > 0) json.Append(',');
                json.Append("{\"rule_id\":\"").Append(Escape(entry.RuleId))
                    .Append("\",\"points\":").Append(entry.Points)
                    .Append(",\"elapsed_sec\":")
                    .Append(entry.Elapsed.ToString("0.000", CultureInfo.InvariantCulture))
                    .Append(",\"source\":\"").Append(Escape(entry.Source))
                    .Append("\",\"detail\":\"").Append(Escape(entry.Detail)).Append("\"}");
            }
            json.Append("]}");
            ros.Publish(scoreTopic, new StringMsg(json.ToString()));
        }

        static string Escape(string value) => string.IsNullOrEmpty(value)
            ? string.Empty : value.Replace("\\", "\\\\").Replace("\"", "\\\"");
    }
}
