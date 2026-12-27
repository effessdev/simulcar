# SimulCar

SimulCar is a Bluetooth-controlled toy car that runs a physics model of a regular sized car underneath. So you get the feel of driving a larger car.

## Driving the car using the controller

Link to the controller:

https://effessdev.github.io/simulcar/controller.html

## Driving the car using nRF Connect

The device advertises as `SimulCar` and exposes one primary service,
`6d5a0001-8b1f-4f2e-9c3d-1a2b3c4d5e6f`, with four characteristics:

| Characteristic | UUID                                   | Access        | Value                                       |
| -------------- | -------------------------------------- | ------------- | ------------------------------------------- |
| Throttle       | `6d5a0002-8b1f-4f2e-9c3d-1a2b3c4d5e6f` | read / write  | 1 byte, pedal travel in percent (0 - 100)   |
| Brake          | `6d5a0003-8b1f-4f2e-9c3d-1a2b3c4d5e6f` | read / write  | 1 byte, pedal travel in percent (0 - 100)   |
| Speed          | `6d5a0004-8b1f-4f2e-9c3d-1a2b3c4d5e6f` | read / notify | 2 bytes little endian, km/h                 |
| Steering       | `6d5a0005-8b1f-4f2e-9c3d-1a2b3c4d5e6f` | read / write  | 1 byte signed, turn in percent (-100 - 100) |

In nRF Connect:

1. Connect to `SimulCar` and open the unknown service with the UUID above.
2. Write `Throttle` as UINT8 between 0 and 100 - 60 means 60 % throttle.
3. Write `Brake` the same way; both pedals can be applied at once.
4. Write `Steering` as SINT8 between -100 and 100 - 0 means straight, negative
   turns left and positive turns right.
5. Enable notifications on `Speed` to watch the road speed live.

Losing the connection releases both pedals and centres the steering, so a
controller that walks away does not leave the car driving or turning. The serial
console prints pedal positions, steering and speed every 500 ms.
