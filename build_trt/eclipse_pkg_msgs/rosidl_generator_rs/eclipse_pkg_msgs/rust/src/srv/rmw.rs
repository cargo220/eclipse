#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



#[link(name = "eclipse_pkg_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__eclipse_pkg_msgs__srv__GpsGoal_Request() -> *const std::ffi::c_void;
}

#[link(name = "eclipse_pkg_msgs__rosidl_generator_c")]
extern "C" {
    fn eclipse_pkg_msgs__srv__GpsGoal_Request__init(msg: *mut GpsGoal_Request) -> bool;
    fn eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GpsGoal_Request>, size: usize) -> bool;
    fn eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GpsGoal_Request>);
    fn eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GpsGoal_Request>, out_seq: *mut rosidl_runtime_rs::Sequence<GpsGoal_Request>) -> bool;
}

// Corresponds to eclipse_pkg_msgs__srv__GpsGoal_Request
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GpsGoal_Request {

    // This member is not documented.
    #[allow(missing_docs)]
    pub latitude: f64,


    // This member is not documented.
    #[allow(missing_docs)]
    pub longitude: f64,

}



impl Default for GpsGoal_Request {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !eclipse_pkg_msgs__srv__GpsGoal_Request__init(&mut msg as *mut _) {
        panic!("Call to eclipse_pkg_msgs__srv__GpsGoal_Request__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GpsGoal_Request {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__srv__GpsGoal_Request__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GpsGoal_Request {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GpsGoal_Request where Self: Sized {
  const TYPE_NAME: &'static str = "eclipse_pkg_msgs/srv/GpsGoal_Request";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__eclipse_pkg_msgs__srv__GpsGoal_Request() }
  }
}


#[link(name = "eclipse_pkg_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_message_type_support_handle__eclipse_pkg_msgs__srv__GpsGoal_Response() -> *const std::ffi::c_void;
}

#[link(name = "eclipse_pkg_msgs__rosidl_generator_c")]
extern "C" {
    fn eclipse_pkg_msgs__srv__GpsGoal_Response__init(msg: *mut GpsGoal_Response) -> bool;
    fn eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__init(seq: *mut rosidl_runtime_rs::Sequence<GpsGoal_Response>, size: usize) -> bool;
    fn eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__fini(seq: *mut rosidl_runtime_rs::Sequence<GpsGoal_Response>);
    fn eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__copy(in_seq: &rosidl_runtime_rs::Sequence<GpsGoal_Response>, out_seq: *mut rosidl_runtime_rs::Sequence<GpsGoal_Response>) -> bool;
}

// Corresponds to eclipse_pkg_msgs__srv__GpsGoal_Response
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]


// This struct is not documented.
#[allow(missing_docs)]

#[allow(non_camel_case_types)]
#[repr(C)]
#[derive(Clone, Debug, PartialEq, PartialOrd)]
pub struct GpsGoal_Response {

    // This member is not documented.
    #[allow(missing_docs)]
    pub accepted: bool,


    // This member is not documented.
    #[allow(missing_docs)]
    pub message: rosidl_runtime_rs::String,

}



impl Default for GpsGoal_Response {
  fn default() -> Self {
    unsafe {
      let mut msg = std::mem::zeroed();
      if !eclipse_pkg_msgs__srv__GpsGoal_Response__init(&mut msg as *mut _) {
        panic!("Call to eclipse_pkg_msgs__srv__GpsGoal_Response__init() failed");
      }
      msg
    }
  }
}

impl rosidl_runtime_rs::SequenceAlloc for GpsGoal_Response {
  fn sequence_init(seq: &mut rosidl_runtime_rs::Sequence<Self>, size: usize) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__init(seq as *mut _, size) }
  }
  fn sequence_fini(seq: &mut rosidl_runtime_rs::Sequence<Self>) {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__fini(seq as *mut _) }
  }
  fn sequence_copy(in_seq: &rosidl_runtime_rs::Sequence<Self>, out_seq: &mut rosidl_runtime_rs::Sequence<Self>) -> bool {
    // SAFETY: This is safe since the pointer is guaranteed to be valid/initialized.
    unsafe { eclipse_pkg_msgs__srv__GpsGoal_Response__Sequence__copy(in_seq, out_seq as *mut _) }
  }
}

impl rosidl_runtime_rs::Message for GpsGoal_Response {
  type RmwMsg = Self;
  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> { msg_cow }
  fn from_rmw_message(msg: Self::RmwMsg) -> Self { msg }
}

impl rosidl_runtime_rs::RmwMessage for GpsGoal_Response where Self: Sized {
  const TYPE_NAME: &'static str = "eclipse_pkg_msgs/srv/GpsGoal_Response";
  fn get_type_support() -> *const std::ffi::c_void {
    // SAFETY: No preconditions for this function.
    unsafe { rosidl_typesupport_c__get_message_type_support_handle__eclipse_pkg_msgs__srv__GpsGoal_Response() }
  }
}






#[link(name = "eclipse_pkg_msgs__rosidl_typesupport_c")]
extern "C" {
    fn rosidl_typesupport_c__get_service_type_support_handle__eclipse_pkg_msgs__srv__GpsGoal() -> *const std::ffi::c_void;
}

// Corresponds to eclipse_pkg_msgs__srv__GpsGoal
#[allow(missing_docs, non_camel_case_types)]
pub struct GpsGoal;

impl rosidl_runtime_rs::Service for GpsGoal {
    type Request = GpsGoal_Request;
    type Response = GpsGoal_Response;

    fn get_type_support() -> *const std::ffi::c_void {
        // SAFETY: No preconditions for this function.
        unsafe { rosidl_typesupport_c__get_service_type_support_handle__eclipse_pkg_msgs__srv__GpsGoal() }
    }
}


