#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};



// Corresponds to eclipse_pkg_msgs__msg__PresentCurrent

// This struct is not documented.
#[allow(missing_docs)]

#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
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
    <Self as rosidl_runtime_rs::Message>::from_rmw_message(super::msg::rmw::PresentCurrent::default())
  }
}

impl rosidl_runtime_rs::Message for PresentCurrent {
  type RmwMsg = super::msg::rmw::PresentCurrent;

  fn into_rmw_message(msg_cow: std::borrow::Cow<'_, Self>) -> std::borrow::Cow<'_, Self::RmwMsg> {
    match msg_cow {
      std::borrow::Cow::Owned(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
        data1: msg.data1,
        data2: msg.data2,
      }),
      std::borrow::Cow::Borrowed(msg) => std::borrow::Cow::Owned(Self::RmwMsg {
      data1: msg.data1,
      data2: msg.data2,
      })
    }
  }

  fn from_rmw_message(msg: Self::RmwMsg) -> Self {
    Self {
      data1: msg.data1,
      data2: msg.data2,
    }
  }
}


