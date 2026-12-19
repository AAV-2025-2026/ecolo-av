//! What Ravensim's nodes share: stamps, `/system/source`, the fault parameter, running
//! until Ctrl-C. Their rules are `sim-parts`', with no ROS.

use std::sync::{Arc, Mutex};

use anyhow::{bail, Context as _, Result};
use rclrs::*;
use ros_env::aav_interfaces::msg::{DataSource, SensorSource};
use ros_env::builtin_interfaces::msg::Time;
use sim_parts::fault::{Fault, Mode, Sensor};

/// The node clock's now, as a ROS stamp.
#[must_use]
pub fn now_stamp(node: &Node) -> Time {
    node.get_clock().now().to_ros_msg().unwrap_or_default()
}

/// A stamp as seconds.
#[must_use]
pub fn seconds(t: &Time) -> f64 {
    f64::from(t.sec) + f64::from(t.nanosec) * 1e-9
}

/// Who a stand-in says it is, on `/system/source`: never REAL.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Ravensim.
    Sim,
    /// The stands model (`aav_stands`): the real car on its stands.
    Stands,
    /// The bench's stand-ins.
    Bench,
}

impl Source {
    /// `SensorSource`'s number.
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Source::Sim => SensorSource::SIM,
            Source::Stands => SensorSource::STANDS,
            Source::Bench => SensorSource::BENCH,
        }
    }

    /// The `source` parameter, read only: one of `allowed`, else an error that names them.
    ///
    /// # Errors
    ///
    /// The value isn't one of `allowed`.
    pub fn declare(
        node: &Node,
        default: &str,
        allowed: &[(&str, Source)],
    ) -> Result<(Source, ReadOnlyParameter<Arc<str>>)> {
        let p: ReadOnlyParameter<Arc<str>> = node
            .declare_parameter("source")
            .default(default.into())
            .read_only()?;
        let value = p.get();
        match allowed.iter().find(|(name, _)| **name == *value) {
            Some((_, source)) => Ok((*source, p)),
            None => {
                let names: Vec<_> = allowed.iter().map(|(n, _)| *n).collect();
                bail!("source:={value}: {}", names.join(" or "))
            }
        }
    }
}

/// Say once, latched, on `topic` (`system/source` for Ravensim's nodes, relative as the
/// Python's; `/system/source` for the bench's), where these topics' data comes from. Keep
/// the publisher: the announcement goes with it.
///
/// # Errors
///
/// The publisher can't be made or the message can't be sent.
pub fn announce(
    node: &Node,
    topic: &str,
    source: Source,
    sensors: &[(&str, &str)],
) -> Result<Publisher<DataSource>> {
    let publisher =
        node.create_publisher::<DataSource>(topic.keep_last(1).reliable().transient_local())?;
    let mut msg = DataSource {
        announcer: node.name(),
        sensors: sensors
            .iter()
            .map(|(name, topic)| SensorSource {
                name: (*name).into(),
                topic: (*topic).into(),
                source: source.code(),
            })
            .collect(),
        ..DataSource::default()
    };
    msg.header.stamp = now_stamp(node);
    publisher.publish(msg)?;
    Ok(publisher)
}

/// A sensor's `fault.<sensor>` parameter and its [`Fault`]: set while the node runs
/// (`pixi run sim-fault gps stop`), checked when set.
pub struct FaultParam<T> {
    param: MandatoryParameter<Arc<str>>,
    fault: Fault<T>,
    sensor: Sensor,
    logger: Logger,
}

impl<T: Clone> FaultParam<T> {
    /// Declare `fault.<sensor>`, ok to start with.
    ///
    /// # Errors
    ///
    /// The parameter can't be declared (or was given a mode the sensor hasn't).
    pub fn declare(node: &Node, sensor: Sensor) -> Result<Self> {
        let param = node
            .declare_parameter::<Arc<str>>(format!("fault.{}", sensor.name()).as_str())
            .default("ok".into())
            .validate(move |v: &Arc<str>| sensor.check(v).map(|_| ()))
            .mandatory()
            .with_context(|| format!("parameter fault.{}", sensor.name()))?;
        let mut out = FaultParam {
            param,
            fault: Fault::new(sensor),
            sensor,
            logger: node.logger().clone(),
        };
        out.refresh();
        Ok(out)
    }

    /// Take a new value of the parameter, if it changed, and say so.
    fn refresh(&mut self) {
        let Ok(mode) = self.sensor.check(&self.param.get()) else {
            return;
        };
        if mode == self.fault.mode() || self.fault.switch(mode).is_err() {
            return;
        }
        if mode == Mode::Ok {
            log_info!(&self.logger, "fault cleared: {} ok", self.sensor.name());
        } else {
            log_warn!(
                &self.logger,
                "FAULT ON PURPOSE: {} {}",
                self.sensor.name(),
                mode
            );
        }
    }

    /// The fault now.
    pub fn mode(&mut self) -> Mode {
        self.refresh();
        self.fault.mode()
    }

    /// `msg` through the fault (None: send nothing); `now` (s) times a drift.
    pub fn apply(
        &mut self,
        msg: T,
        now: f64,
        change: impl FnOnce(&mut T, sim_parts::fault::Change),
    ) -> Option<T> {
        self.refresh();
        self.fault.apply(msg, now, change)
    }
}

/// Spin the executor until Ctrl-C (or launch) stops it.
///
/// # Errors
///
/// The signal handler can't be set, or spinning fails.
pub fn spin(mut executor: Executor) -> Result<()> {
    let commands = Arc::clone(executor.commands());
    ctrlc::set_handler(move || commands.halt_spinning())?;
    executor.spin(SpinOptions::default()).first_error()?;
    Ok(())
}

/// Shared state for callbacks.
pub type Shared<T> = Arc<Mutex<T>>;

/// A value to share between callbacks.
pub fn shared<T>(value: T) -> Shared<T> {
    Arc::new(Mutex::new(value))
}

/// A `PointCloud2`'s layout and bytes, for `cloud-view` to read.
#[must_use]
pub fn view(msg: &ros_env::sensor_msgs::msg::PointCloud2) -> cloud_view::CloudView<'_> {
    cloud_view::CloudView {
        fields: msg
            .fields
            .iter()
            .map(|f| cloud_view::Field {
                name: f.name.as_str(),
                offset: f.offset,
                datatype: f.datatype,
                count: f.count,
            })
            .collect(),
        width: msg.width,
        height: msg.height,
        point_step: msg.point_step,
        row_step: msg.row_step,
        is_bigendian: msg.is_bigendian,
        data: &msg.data,
    }
}

/// A flat cloud of float32 fields, little-endian, as `sensor_msgs_py`'s `create_cloud`
/// writes it (`is_dense` false).
#[must_use]
pub fn float_cloud<const N: usize>(
    header: ros_env::std_msgs::msg::Header,
    names: [&str; N],
    points: &[[f32; N]],
) -> ros_env::sensor_msgs::msg::PointCloud2 {
    use ros_env::sensor_msgs::msg::{PointCloud2, PointField};
    let step = 4 * u32::try_from(N).unwrap_or(0);
    let width = u32::try_from(points.len()).unwrap_or(u32::MAX);
    PointCloud2 {
        header,
        height: 1,
        width,
        fields: (0u32..)
            .zip(names)
            .map(|(i, name)| PointField {
                name: name.into(),
                offset: 4 * i,
                datatype: PointField::FLOAT32,
                count: 1,
            })
            .collect(),
        is_bigendian: false,
        point_step: step,
        row_step: step * width,
        data: points
            .iter()
            .flat_map(|p| p.iter().flat_map(|v| v.to_le_bytes()))
            .collect(),
        is_dense: false,
    }
}
