/// Euler-Winkel (roll, pitch, yaw), entspricht `eulerangle<float>`
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct EulerAngle {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}
