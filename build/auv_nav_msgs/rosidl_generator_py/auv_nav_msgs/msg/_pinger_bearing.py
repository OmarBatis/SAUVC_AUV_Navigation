# generated from rosidl_generator_py/resource/_idl.py.em
# with input from auv_nav_msgs:msg/PingerBearing.idl
# generated code does not contain a copyright notice


# Import statements for member types

import builtins  # noqa: E402, I100

import math  # noqa: E402, I100

import rosidl_parser.definition  # noqa: E402, I100


class Metaclass_PingerBearing(type):
    """Metaclass of message 'PingerBearing'."""

    _CREATE_ROS_MESSAGE = None
    _CONVERT_FROM_PY = None
    _CONVERT_TO_PY = None
    _DESTROY_ROS_MESSAGE = None
    _TYPE_SUPPORT = None

    __constants = {
    }

    @classmethod
    def __import_type_support__(cls):
        try:
            from rosidl_generator_py import import_type_support
            module = import_type_support('auv_nav_msgs')
        except ImportError:
            import logging
            import traceback
            logger = logging.getLogger(
                'auv_nav_msgs.msg.PingerBearing')
            logger.debug(
                'Failed to import needed modules for type support:\n' +
                traceback.format_exc())
        else:
            cls._CREATE_ROS_MESSAGE = module.create_ros_message_msg__msg__pinger_bearing
            cls._CONVERT_FROM_PY = module.convert_from_py_msg__msg__pinger_bearing
            cls._CONVERT_TO_PY = module.convert_to_py_msg__msg__pinger_bearing
            cls._TYPE_SUPPORT = module.type_support_msg__msg__pinger_bearing
            cls._DESTROY_ROS_MESSAGE = module.destroy_ros_message_msg__msg__pinger_bearing

            from geometry_msgs.msg import Vector3
            if Vector3.__class__._TYPE_SUPPORT is None:
                Vector3.__class__.__import_type_support__()

            from std_msgs.msg import Header
            if Header.__class__._TYPE_SUPPORT is None:
                Header.__class__.__import_type_support__()

    @classmethod
    def __prepare__(cls, name, bases, **kwargs):
        # list constant names here so that they appear in the help text of
        # the message class under "Data and other attributes defined here:"
        # as well as populate each message instance
        return {
        }


class PingerBearing(metaclass=Metaclass_PingerBearing):
    """Message class 'PingerBearing'."""

    __slots__ = [
        '_header',
        '_valid',
        '_frequency_hz',
        '_snr_db',
        '_direction',
        '_angular_std_rad',
        '_reason',
    ]

    _fields_and_field_types = {
        'header': 'std_msgs/Header',
        'valid': 'boolean',
        'frequency_hz': 'float',
        'snr_db': 'float',
        'direction': 'geometry_msgs/Vector3',
        'angular_std_rad': 'float',
        'reason': 'string',
    }

    SLOT_TYPES = (
        rosidl_parser.definition.NamespacedType(['std_msgs', 'msg'], 'Header'),  # noqa: E501
        rosidl_parser.definition.BasicType('boolean'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.NamespacedType(['geometry_msgs', 'msg'], 'Vector3'),  # noqa: E501
        rosidl_parser.definition.BasicType('float'),  # noqa: E501
        rosidl_parser.definition.UnboundedString(),  # noqa: E501
    )

    def __init__(self, **kwargs):
        assert all('_' + key in self.__slots__ for key in kwargs.keys()), \
            'Invalid arguments passed to constructor: %s' % \
            ', '.join(sorted(k for k in kwargs.keys() if '_' + k not in self.__slots__))
        from std_msgs.msg import Header
        self.header = kwargs.get('header', Header())
        self.valid = kwargs.get('valid', bool())
        self.frequency_hz = kwargs.get('frequency_hz', float())
        self.snr_db = kwargs.get('snr_db', float())
        from geometry_msgs.msg import Vector3
        self.direction = kwargs.get('direction', Vector3())
        self.angular_std_rad = kwargs.get('angular_std_rad', float())
        self.reason = kwargs.get('reason', str())

    def __repr__(self):
        typename = self.__class__.__module__.split('.')
        typename.pop()
        typename.append(self.__class__.__name__)
        args = []
        for s, t in zip(self.__slots__, self.SLOT_TYPES):
            field = getattr(self, s)
            fieldstr = repr(field)
            # We use Python array type for fields that can be directly stored
            # in them, and "normal" sequences for everything else.  If it is
            # a type that we store in an array, strip off the 'array' portion.
            if (
                isinstance(t, rosidl_parser.definition.AbstractSequence) and
                isinstance(t.value_type, rosidl_parser.definition.BasicType) and
                t.value_type.typename in ['float', 'double', 'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64']
            ):
                if len(field) == 0:
                    fieldstr = '[]'
                else:
                    assert fieldstr.startswith('array(')
                    prefix = "array('X', "
                    suffix = ')'
                    fieldstr = fieldstr[len(prefix):-len(suffix)]
            args.append(s[1:] + '=' + fieldstr)
        return '%s(%s)' % ('.'.join(typename), ', '.join(args))

    def __eq__(self, other):
        if not isinstance(other, self.__class__):
            return False
        if self.header != other.header:
            return False
        if self.valid != other.valid:
            return False
        if self.frequency_hz != other.frequency_hz:
            return False
        if self.snr_db != other.snr_db:
            return False
        if self.direction != other.direction:
            return False
        if self.angular_std_rad != other.angular_std_rad:
            return False
        if self.reason != other.reason:
            return False
        return True

    @classmethod
    def get_fields_and_field_types(cls):
        from copy import copy
        return copy(cls._fields_and_field_types)

    @builtins.property
    def header(self):
        """Message field 'header'."""
        return self._header

    @header.setter
    def header(self, value):
        if __debug__:
            from std_msgs.msg import Header
            assert \
                isinstance(value, Header), \
                "The 'header' field must be a sub message of type 'Header'"
        self._header = value

    @builtins.property
    def valid(self):
        """Message field 'valid'."""
        return self._valid

    @valid.setter
    def valid(self, value):
        if __debug__:
            assert \
                isinstance(value, bool), \
                "The 'valid' field must be of type 'bool'"
        self._valid = value

    @builtins.property
    def frequency_hz(self):
        """Message field 'frequency_hz'."""
        return self._frequency_hz

    @frequency_hz.setter
    def frequency_hz(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'frequency_hz' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'frequency_hz' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._frequency_hz = value

    @builtins.property
    def snr_db(self):
        """Message field 'snr_db'."""
        return self._snr_db

    @snr_db.setter
    def snr_db(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'snr_db' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'snr_db' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._snr_db = value

    @builtins.property
    def direction(self):
        """Message field 'direction'."""
        return self._direction

    @direction.setter
    def direction(self, value):
        if __debug__:
            from geometry_msgs.msg import Vector3
            assert \
                isinstance(value, Vector3), \
                "The 'direction' field must be a sub message of type 'Vector3'"
        self._direction = value

    @builtins.property
    def angular_std_rad(self):
        """Message field 'angular_std_rad'."""
        return self._angular_std_rad

    @angular_std_rad.setter
    def angular_std_rad(self, value):
        if __debug__:
            assert \
                isinstance(value, float), \
                "The 'angular_std_rad' field must be of type 'float'"
            assert not (value < -3.402823466e+38 or value > 3.402823466e+38) or math.isinf(value), \
                "The 'angular_std_rad' field must be a float in [-3.402823466e+38, 3.402823466e+38]"
        self._angular_std_rad = value

    @builtins.property
    def reason(self):
        """Message field 'reason'."""
        return self._reason

    @reason.setter
    def reason(self, value):
        if __debug__:
            assert \
                isinstance(value, str), \
                "The 'reason' field must be of type 'str'"
        self._reason = value
