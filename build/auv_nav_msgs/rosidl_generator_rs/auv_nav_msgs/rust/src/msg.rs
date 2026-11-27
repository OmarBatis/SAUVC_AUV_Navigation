#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to auv_nav_msgs__msg__Target
/// Geometry is expressed in TargetArray.header.frame_id; SI units.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Target {

    // This member is not documented.
    #[allow(missing_docs)]
    pub observed_at: builtin_interfaces::msg::Time,


    // This member is not documented.
    #[allow(missing_docs)]
    pub track_id: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub hits: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub class_id: u8,


    // This member is not documented.
    #[allow(missing_docs)]
    pub label: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub confidence: f32,

    /// Euclidean camera-to-target range when last observed, in metres.
    pub range_from_camera: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: geometry_msgs::msg::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position_covariance: [f64; 9],


    // This member is not documented.
    #[allow(missing_docs)]
    pub normal: geometry_msgs::msg::Vector3,


    // This member is not documented.
    #[allow(missing_docs)]
    pub normal_valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub radius: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub height: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub camera: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub method: std::string::String,

}



impl Default for Target {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::Target::default())
  }
}

impl rosidl_runtime_rs::Message for Target {
  type RmwMsg = super::msg::rmw::Target;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        observed_at: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.observed_at)).into_owned(),
        track_id: msg.track_id,
        hits: msg.hits,
        class_id: msg.class_id,
        label: msg.label.as_str().into(),
        confidence: msg.confidence,
        range_from_camera: msg.range_from_camera,
        position: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Owned(msg.position)).into_owned(),
        position_covariance: msg.position_covariance,
        normal: geometry_msgs::msg::Vector3::into_rmw_message(std::borrow::Cow::Owned(msg.normal)).into_owned(),
        normal_valid: msg.normal_valid,
        radius: msg.radius,
        height: msg.height,
        camera: msg.camera.as_str().into(),
        method: msg.method.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        observed_at: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.observed_at)).into_owned(),
      track_id: msg.track_id,
      hits: msg.hits,
      class_id: msg.class_id,
        label: msg.label.as_str().into(),
      confidence: msg.confidence,
      range_from_camera: msg.range_from_camera,
        position: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Borrowed(&msg.position)).into_owned(),
        position_covariance: msg.position_covariance,
        normal: geometry_msgs::msg::Vector3::into_rmw_message(std::borrow::Cow::Borrowed(&msg.normal)).into_owned(),
      normal_valid: msg.normal_valid,
      radius: msg.radius,
      height: msg.height,
        camera: msg.camera.as_str().into(),
        method: msg.method.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      observed_at: builtin_interfaces::msg::Time::from_rmw_message(msg.observed_at),
      track_id: msg.track_id,
      hits: msg.hits,
      class_id: msg.class_id,
      label: msg.label.to_string(),
      confidence: msg.confidence,
      range_from_camera: msg.range_from_camera,
      position: geometry_msgs::msg::Point::from_rmw_message(msg.position),
      position_covariance: msg.position_covariance,
      normal: geometry_msgs::msg::Vector3::from_rmw_message(msg.normal),
      normal_valid: msg.normal_valid,
      radius: msg.radius,
      height: msg.height,
      camera: msg.camera.to_string(),
      method: msg.method.to_string(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__TargetArray

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TargetArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub targets: Vec<super::msg::Target>,

}



impl Default for TargetArray {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::TargetArray::default())
  }
}

impl rosidl_runtime_rs::Message for TargetArray {
  type RmwMsg = super::msg::rmw::TargetArray;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        targets: msg.targets
          .into_iter()
          .map(|elem| super::msg::Target::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        targets: msg.targets
          .iter()
          .map(|elem| super::msg::Target::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      targets: msg.targets
          .into_iter()
          .map(super::msg::Target::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__HydrophoneFrame
/// Channel-major, synchronized float PCM. No source ID or ground-truth location.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HydrophoneFrame {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub sample_rate: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub channels: u16,


    // This member is not documented.
    #[allow(missing_docs)]
    pub samples_per_channel: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub samples: Vec<f32>,

}



impl Default for HydrophoneFrame {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::HydrophoneFrame::default())
  }
}

impl rosidl_runtime_rs::Message for HydrophoneFrame {
  type RmwMsg = super::msg::rmw::HydrophoneFrame;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        sample_rate: msg.sample_rate,
        channels: msg.channels,
        samples_per_channel: msg.samples_per_channel,
        samples: msg.samples.into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      sample_rate: msg.sample_rate,
      channels: msg.channels,
      samples_per_channel: msg.samples_per_channel,
        samples: msg.samples.as_slice().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      sample_rate: msg.sample_rate,
      channels: msg.channels,
      samples_per_channel: msg.samples_per_channel,
      samples: msg.samples
          .into_iter()
          .collect(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__PingerBearing

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PingerBearing {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub frequency_hz: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub snr_db: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub direction: geometry_msgs::msg::Vector3,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_std_rad: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: std::string::String,

}



impl Default for PingerBearing {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PingerBearing::default())
  }
}

impl rosidl_runtime_rs::Message for PingerBearing {
  type RmwMsg = super::msg::rmw::PingerBearing;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        valid: msg.valid,
        frequency_hz: msg.frequency_hz,
        snr_db: msg.snr_db,
        direction: geometry_msgs::msg::Vector3::into_rmw_message(std::borrow::Cow::Owned(msg.direction)).into_owned(),
        angular_std_rad: msg.angular_std_rad,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      valid: msg.valid,
      frequency_hz: msg.frequency_hz,
      snr_db: msg.snr_db,
        direction: geometry_msgs::msg::Vector3::into_rmw_message(std::borrow::Cow::Borrowed(&msg.direction)).into_owned(),
      angular_std_rad: msg.angular_std_rad,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      valid: msg.valid,
      frequency_hz: msg.frequency_hz,
      snr_db: msg.snr_db,
      direction: geometry_msgs::msg::Vector3::from_rmw_message(msg.direction),
      angular_std_rad: msg.angular_std_rad,
      reason: msg.reason.to_string(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__PingerEstimate

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PingerEstimate {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: geometry_msgs::msg::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub covariance: [f64; 9],


    // This member is not documented.
    #[allow(missing_docs)]
    pub observations: u32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub baseline_m: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: std::string::String,

}



impl Default for PingerEstimate {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PingerEstimate::default())
  }
}

impl rosidl_runtime_rs::Message for PingerEstimate {
  type RmwMsg = super::msg::rmw::PingerEstimate;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        valid: msg.valid,
        position: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Owned(msg.position)).into_owned(),
        covariance: msg.covariance,
        observations: msg.observations,
        baseline_m: msg.baseline_m,
        reason: msg.reason.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      valid: msg.valid,
        position: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Borrowed(&msg.position)).into_owned(),
        covariance: msg.covariance,
      observations: msg.observations,
      baseline_m: msg.baseline_m,
        reason: msg.reason.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      valid: msg.valid,
      position: geometry_msgs::msg::Point::from_rmw_message(msg.position),
      covariance: msg.covariance,
      observations: msg.observations,
      baseline_m: msg.baseline_m,
      reason: msg.reason.to_string(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__BallObservation
/// One ball observation from the separate ball-perception module (not the
/// three-class Flare/Gate/Drum detector). Position is metric, in base_link.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BallObservation {

    // This member is not documented.
    #[allow(missing_docs)]
    pub observed_at: builtin_interfaces::msg::Time,

    /// front | down | back | up
    pub camera: std::string::String,

    /// payload_ball | golf_ball
    pub label: std::string::String,

    /// in_claw | in_drum | on_floor | on_flare | free | unknown
    pub context: std::string::String,

    /// golf balls: colour of the rod below (red|yellow|blue|unknown)
    pub flare_colour: std::string::String,

    /// base_link
    pub position: geometry_msgs::msg::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position_covariance: [f64; 9],


    // This member is not documented.
    #[allow(missing_docs)]
    pub pixel_u: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pixel_v: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub pixel_radius: f64,

    /// 0..1 evidence score (not a calibrated probability)
    pub confidence: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub method: std::string::String,

}



impl Default for BallObservation {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::BallObservation::default())
  }
}

impl rosidl_runtime_rs::Message for BallObservation {
  type RmwMsg = super::msg::rmw::BallObservation;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        observed_at: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Owned(msg.observed_at)).into_owned(),
        camera: msg.camera.as_str().into(),
        label: msg.label.as_str().into(),
        context: msg.context.as_str().into(),
        flare_colour: msg.flare_colour.as_str().into(),
        position: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Owned(msg.position)).into_owned(),
        position_covariance: msg.position_covariance,
        pixel_u: msg.pixel_u,
        pixel_v: msg.pixel_v,
        pixel_radius: msg.pixel_radius,
        confidence: msg.confidence,
        method: msg.method.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        observed_at: builtin_interfaces::msg::Time::into_rmw_message(std::borrow::Cow::Borrowed(&msg.observed_at)).into_owned(),
        camera: msg.camera.as_str().into(),
        label: msg.label.as_str().into(),
        context: msg.context.as_str().into(),
        flare_colour: msg.flare_colour.as_str().into(),
        position: geometry_msgs::msg::Point::into_rmw_message(std::borrow::Cow::Borrowed(&msg.position)).into_owned(),
        position_covariance: msg.position_covariance,
      pixel_u: msg.pixel_u,
      pixel_v: msg.pixel_v,
      pixel_radius: msg.pixel_radius,
      confidence: msg.confidence,
        method: msg.method.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      observed_at: builtin_interfaces::msg::Time::from_rmw_message(msg.observed_at),
      camera: msg.camera.to_string(),
      label: msg.label.to_string(),
      context: msg.context.to_string(),
      flare_colour: msg.flare_colour.to_string(),
      position: geometry_msgs::msg::Point::from_rmw_message(msg.position),
      position_covariance: msg.position_covariance,
      pixel_u: msg.pixel_u,
      pixel_v: msg.pixel_v,
      pixel_radius: msg.pixel_radius,
      confidence: msg.confidence,
      method: msg.method.to_string(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__BallObservationArray

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BallObservationArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub balls: Vec<super::msg::BallObservation>,

}



impl Default for BallObservationArray {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::BallObservationArray::default())
  }
}

impl rosidl_runtime_rs::Message for BallObservationArray {
  type RmwMsg = super::msg::rmw::BallObservationArray;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        balls: msg.balls
          .into_iter()
          .map(|elem| super::msg::BallObservation::into_rmw_message(std::borrow::Cow::Owned(elem)).into_owned())
          .collect(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
        balls: msg.balls
          .iter()
          .map(|elem| super::msg::BallObservation::into_rmw_message(std::borrow::Cow::Borrowed(elem)).into_owned())
          .collect(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      balls: msg.balls
          .into_iter()
          .map(super::msg::BallObservation::from_rmw_message)
          .collect(),
    }
  }
}


// Corresponds to auv_nav_msgs__msg__ManipulatorState
/// Caging-claw feedback. Only measured signals: joint feedback, the palm
/// presence switch and the down camera. No simulator-internal grasp state.

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ManipulatorState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::Header,

    /// measured stage position
    pub extension: f64,

    /// last commanded stage position
    pub extension_command: f64,

    /// measured finger joint positions
    pub finger_positions: Vec<f64>,

    /// last commanded finger position
    pub finger_command: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fingers_closed: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub fingers_open: bool,

    /// palm presence switch
    pub ball_present: bool,

    /// down camera sees the ball at the tool point
    pub visual_possession: bool,

    /// tool point currently visible to the down camera
    pub visual_check_available: bool,

    /// commanded motion not progressing
    pub stalled: bool,

    /// IDLE | MOVING | HOLDING_BALL | EMPTY | FAULT
    pub state: std::string::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub last_event: std::string::String,

}



impl Default for ManipulatorState {
  fn default() -> Self {
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::ManipulatorState::default())
  }
}

impl rosidl_runtime_rs::Message for ManipulatorState {
  type RmwMsg = super::msg::rmw::ManipulatorState;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Owned(msg.header)).into_owned(),
        extension: msg.extension,
        extension_command: msg.extension_command,
        finger_positions: msg.finger_positions.into(),
        finger_command: msg.finger_command,
        fingers_closed: msg.fingers_closed,
        fingers_open: msg.fingers_open,
        ball_present: msg.ball_present,
        visual_possession: msg.visual_possession,
        visual_check_available: msg.visual_check_available,
        stalled: msg.stalled,
        state: msg.state.as_str().into(),
        last_event: msg.last_event.as_str().into(),
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        header: std_msgs::msg::Header::into_rmw_message(std::borrow::Cow::Borrowed(&msg.header)).into_owned(),
      extension: msg.extension,
      extension_command: msg.extension_command,
        finger_positions: msg.finger_positions.as_slice().into(),
      finger_command: msg.finger_command,
      fingers_closed: msg.fingers_closed,
      fingers_open: msg.fingers_open,
      ball_present: msg.ball_present,
      visual_possession: msg.visual_possession,
      visual_check_available: msg.visual_check_available,
      stalled: msg.stalled,
        state: msg.state.as_str().into(),
        last_event: msg.last_event.as_str().into(),
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      header: std_msgs::msg::Header::from_rmw_message(msg.header),
      extension: msg.extension,
      extension_command: msg.extension_command,
      finger_positions: msg.finger_positions
          .into_iter()
          .collect(),
      finger_command: msg.finger_command,
      fingers_closed: msg.fingers_closed,
      fingers_open: msg.fingers_open,
      ball_present: msg.ball_present,
      visual_possession: msg.visual_possession,
      visual_check_available: msg.visual_check_available,
      stalled: msg.stalled,
      state: msg.state.to_string(),
      last_event: msg.last_event.to_string(),
    }
  }
}


