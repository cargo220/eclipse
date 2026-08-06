#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};


#[link(name = "eclipse_pkg_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__eclipse_pkg_msgs__msg__PresentCurrent() -> *const std::ffi::c_void;
}

#[link(name = "eclipse_pkg_msgs__rosidl_generator_c")]
extern "C" {
    fn eclipse_pkg_msgs__msg__PresentCurrent__init(msg: *mut PresentCurrent) -> bool;
    fn eclipse_pkg_msgs__msg__PresentCurrent__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<PresentCurrent>, size: usize) -> bool;
    fn eclipse_pkg_msgs__msg__PresentCurrent__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<PresentCurrent>);
    fn eclipse_pkg_msgs__msg__PresentCurrent__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<PresentCurrent>, out_seq: *mut rosidl_runtime_rs::Sequence<PresentCurrent>) -> bool;
}

// Corresponds to eclipse_pkg_msgs__msg__PresentCurrent
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct PresentCurrent {

    // This member is not documented.
    #[allow(missing_docs)]
    pub data1: f32,


    // This member is not documented.
    #[allow(missing_docs)]
    pub data2: f32,

}



impl Default for PresentCurrent {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !eclipse_pkg_msgs__msg__PresentCurrent__init(&mut msg as *mut _) {
        panic!("Call to eclipse_pkg_msgs__msg__PresentCurrent__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for PresentCurrent {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__msg__PresentCurrent__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__msg__PresentCurrent__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__msg__PresentCurrent__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for PresentCurrent {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for PresentCurrent where Self: Sized {
  const TYPE_NAME: &'static str = "eclipse_pkg_msgs/msg/PresentCurrent";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__eclipse_pkg_msgs__msg__PresentCurrent() }
  }
}


