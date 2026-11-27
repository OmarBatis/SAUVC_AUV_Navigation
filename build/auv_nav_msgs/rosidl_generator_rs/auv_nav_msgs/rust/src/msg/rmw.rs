#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__Target() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__Target__init(msg: *mut Target) -> bool;
    fn auv_nav_msgs__msg__Target__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<Target>, size: usize) -> bool;
    fn auv_nav_msgs__msg__Target__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<Target>);
    fn auv_nav_msgs__msg__Target__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<Target>, out_seq: *mut rosidl_runtime_rs::Sequence<Target>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__Target
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Geometry is expressed in TargetArray.header.frame_id; SI units.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct Target {

    // This member is not documented.
    #[allow(missing_docs)]
    pub observed_at: builtin_interfaces::msg::rmw::Time,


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
    pub label: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub confidence: f32,

    /// Euclidean camera-to-target range when last observed, in metres.
    pub range_from_camera: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: geometry_msgs::msg::rmw::Point,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position_covariance: [f64; 9],


    // This member is not documented.
    #[allow(missing_docs)]
    pub normal: geometry_msgs::msg::rmw::Vector3,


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
    pub camera: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub method: rosidl_runtime_rs::String,

}



impl Default for Target {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__Target__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__Target__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for Target {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__Target__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__Target__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__Target__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for Target {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for Target where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/Target";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__Target() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__TargetArray() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__TargetArray__init(msg: *mut TargetArray) -> bool;
    fn auv_nav_msgs__msg__TargetArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<TargetArray>, size: usize) -> bool;
    fn auv_nav_msgs__msg__TargetArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<TargetArray>);
    fn auv_nav_msgs__msg__TargetArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<TargetArray>, out_seq: *mut rosidl_runtime_rs::Sequence<TargetArray>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__TargetArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct TargetArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub targets: rosidl_runtime_rs::Sequence<super::super::msg::rmw::Target>,

}



impl Default for TargetArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__TargetArray__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__TargetArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for TargetArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__TargetArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__TargetArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__TargetArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for TargetArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for TargetArray where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/TargetArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__TargetArray() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__HydrophoneFrame() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__HydrophoneFrame__init(msg: *mut HydrophoneFrame) -> bool;
    fn auv_nav_msgs__msg__HydrophoneFrame__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<HydrophoneFrame>, size: usize) -> bool;
    fn auv_nav_msgs__msg__HydrophoneFrame__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<HydrophoneFrame>);
    fn auv_nav_msgs__msg__HydrophoneFrame__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<HydrophoneFrame>, out_seq: *mut rosidl_runtime_rs::Sequence<HydrophoneFrame>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__HydrophoneFrame
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Channel-major, synchronized float PCM. No source ID or ground-truth location.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct HydrophoneFrame {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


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
    pub samples: rosidl_runtime_rs::Sequence<f32>,

}



impl Default for HydrophoneFrame {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__HydrophoneFrame__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__HydrophoneFrame__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for HydrophoneFrame {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__HydrophoneFrame__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__HydrophoneFrame__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__HydrophoneFrame__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for HydrophoneFrame {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for HydrophoneFrame where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/HydrophoneFrame";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__HydrophoneFrame() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__PingerBearing() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__PingerBearing__init(msg: *mut PingerBearing) -> bool;
    fn auv_nav_msgs__msg__PingerBearing__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PingerBearing>, size: usize) -> bool;
    fn auv_nav_msgs__msg__PingerBearing__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PingerBearing>);
    fn auv_nav_msgs__msg__PingerBearing__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PingerBearing>, out_seq: *mut rosidl_runtime_rs::Sequence<PingerBearing>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__PingerBearing
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PingerBearing {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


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
    pub direction: geometry_msgs::msg::rmw::Vector3,


    // This member is not documented.
    #[allow(missing_docs)]
    pub angular_std_rad: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub reason: rosidl_runtime_rs::String,

}



impl Default for PingerBearing {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__PingerBearing__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__PingerBearing__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PingerBearing {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__PingerBearing__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__PingerBearing__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__PingerBearing__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PingerBearing {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PingerBearing where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/PingerBearing";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__PingerBearing() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__PingerEstimate() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__PingerEstimate__init(msg: *mut PingerEstimate) -> bool;
    fn auv_nav_msgs__msg__PingerEstimate__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PingerEstimate>, size: usize) -> bool;
    fn auv_nav_msgs__msg__PingerEstimate__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PingerEstimate>);
    fn auv_nav_msgs__msg__PingerEstimate__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PingerEstimate>, out_seq: *mut rosidl_runtime_rs::Sequence<PingerEstimate>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__PingerEstimate
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PingerEstimate {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub valid: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub position: geometry_msgs::msg::rmw::Point,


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
    pub reason: rosidl_runtime_rs::String,

}



impl Default for PingerEstimate {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__PingerEstimate__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__PingerEstimate__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PingerEstimate {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__PingerEstimate__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__PingerEstimate__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__PingerEstimate__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PingerEstimate {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PingerEstimate where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/PingerEstimate";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__PingerEstimate() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__BallObservation() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__BallObservation__init(msg: *mut BallObservation) -> bool;
    fn auv_nav_msgs__msg__BallObservation__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<BallObservation>, size: usize) -> bool;
    fn auv_nav_msgs__msg__BallObservation__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<BallObservation>);
    fn auv_nav_msgs__msg__BallObservation__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<BallObservation>, out_seq: *mut rosidl_runtime_rs::Sequence<BallObservation>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__BallObservation
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// One ball observation from the separate ball-perception module (not the
/// three-class Flare/Gate/Drum detector). Position is metric, in base_link.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BallObservation {

    // This member is not documented.
    #[allow(missing_docs)]
    pub observed_at: builtin_interfaces::msg::rmw::Time,

    /// front | down | back | up
    pub camera: rosidl_runtime_rs::String,

    /// payload_ball | golf_ball
    pub label: rosidl_runtime_rs::String,

    /// in_claw | in_drum | on_floor | on_flare | free | unknown
    pub context: rosidl_runtime_rs::String,

    /// golf balls: colour of the rod below (red|yellow|blue|unknown)
    pub flare_colour: rosidl_runtime_rs::String,

    /// base_link
    pub position: geometry_msgs::msg::rmw::Point,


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
    pub method: rosidl_runtime_rs::String,

}



impl Default for BallObservation {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__BallObservation__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__BallObservation__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for BallObservation {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__BallObservation__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__BallObservation__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__BallObservation__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for BallObservation {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for BallObservation where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/BallObservation";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__BallObservation() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__BallObservationArray() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__BallObservationArray__init(msg: *mut BallObservationArray) -> bool;
    fn auv_nav_msgs__msg__BallObservationArray__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<BallObservationArray>, size: usize) -> bool;
    fn auv_nav_msgs__msg__BallObservationArray__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<BallObservationArray>);
    fn auv_nav_msgs__msg__BallObservationArray__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<BallObservationArray>, out_seq: *mut rosidl_runtime_rs::Sequence<BallObservationArray>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__BallObservationArray
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct BallObservationArray {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,


    // This member is not documented.
    #[allow(missing_docs)]
    pub balls: rosidl_runtime_rs::Sequence<super::super::msg::rmw::BallObservation>,

}



impl Default for BallObservationArray {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__BallObservationArray__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__BallObservationArray__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for BallObservationArray {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__BallObservationArray__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__BallObservationArray__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__BallObservationArray__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for BallObservationArray {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for BallObservationArray where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/BallObservationArray";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__BallObservationArray() }
  }
}


#[link(name = "auv_nav_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__ManipulatorState() -> *const std::ffi::c_void;
}

#[link(name = "auv_nav_msgs__rosidl_generator_c")]
extern "C" {
    fn auv_nav_msgs__msg__ManipulatorState__init(msg: *mut ManipulatorState) -> bool;
    fn auv_nav_msgs__msg__ManipulatorState__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<ManipulatorState>, size: usize) -> bool;
    fn auv_nav_msgs__msg__ManipulatorState__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<ManipulatorState>);
    fn auv_nav_msgs__msg__ManipulatorState__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<ManipulatorState>, out_seq: *mut rosidl_runtime_rs::Sequence<ManipulatorState>) -> bool;
}

// Corresponds to auv_nav_msgs__msg__ManipulatorState
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]

/// Caging-claw feedback. Only measured signals: joint feedback, the palm
/// presence switch and the down camera. No simulator-internal grasp state.

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct ManipulatorState {

    // This member is not documented.
    #[allow(missing_docs)]
    pub header: std_msgs::msg::rmw::Header,

    /// measured stage position
    pub extension: f64,

    /// last commanded stage position
    pub extension_command: f64,

    /// measured finger joint positions
    pub finger_positions: rosidl_runtime_rs::Sequence<f64>,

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
    pub state: rosidl_runtime_rs::String,


    // This member is not documented.
    #[allow(missing_docs)]
    pub last_event: rosidl_runtime_rs::String,

}



impl Default for ManipulatorState {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !auv_nav_msgs__msg__ManipulatorState__init(&mut msg as *mut _) {
        panic!("Call to auv_nav_msgs__msg__ManipulatorState__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for ManipulatorState {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__ManipulatorState__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__ManipulatorState__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { auv_nav_msgs__msg__ManipulatorState__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for ManipulatorState {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for ManipulatorState where Self: Sized {
  const TYPE_NAME: &'static str = "auv_nav_msgs/msg/ManipulatorState";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__auv_nav_msgs__msg__ManipulatorState() }
  }
}


