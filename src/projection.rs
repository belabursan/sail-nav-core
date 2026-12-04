use crate::types::LatLon;

const EARTH_RADIUS_M: f64 = 6_378_137.0;

/// 2D Cartesian vector in local East-North meters.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec2 {
    pub x: f64, // East (meters)
    pub y: f64, // North (meters)
}

impl Vec2 {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    #[allow(clippy::should_implement_trait)]
    pub fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }

     #[allow(clippy::should_implement_trait)]
    pub fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y)
    }

    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s)
    }

    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y
    }

    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    pub fn normalized(self) -> Option<Self> {
        let n = self.norm();
        if n > 1e-12 {
            Some(self.scale(1.0 / n))
        } else {
            None
        }
    }

    /// Creates a unit vector from a navigation bearing in degrees (0° = North/+y, 90° = East/+x).
    pub fn from_nav_degrees(deg: f64) -> Self {
        let rad = deg.to_radians();
        Self::new(rad.sin(), rad.cos())
    }

    /// Converts a vector to navigation bearing in degrees [0.0, 360.0).
    pub fn to_nav_degrees(self) -> f64 {
        let deg = self.x.atan2(self.y).to_degrees();
        deg.rem_euclid(360.0)
    }
}

/// Anchored local tangent-plane projector converting WGS84 (lat, lon) <-> flat ENU meters.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnuProjector {
    origin: LatLon,
    cos_lat0: f64,
}

impl EnuProjector {
    pub fn new(origin: LatLon) -> Self {
        Self {
            origin,
            cos_lat0: origin.lat.to_radians().cos(),
        }
    }

    pub fn origin(&self) -> LatLon {
        self.origin
    }

    pub fn to_enu(&self, pos: LatLon) -> Vec2 {
        let d_lat = (pos.lat - self.origin.lat).to_radians();
        let d_lon = (pos.lon - self.origin.lon).to_radians();
        Vec2::new(
            d_lon * EARTH_RADIUS_M * self.cos_lat0,
            d_lat * EARTH_RADIUS_M,
        )
    }

    pub fn to_lat_lon(&self, enu: Vec2) -> LatLon {
        let d_lat_rad = enu.y / EARTH_RADIUS_M;
        let d_lon_rad = if self.cos_lat0.abs() > 1e-12 {
            enu.x / (EARTH_RADIUS_M * self.cos_lat0)
        } else {
            0.0
        };
        LatLon::new(
            self.origin.lat + d_lat_rad.to_degrees(),
            self.origin.lon + d_lon_rad.to_degrees(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_enu_projection() {
        // Öresund / Lund coastal coordinates (~55.7° N)
        let origin = LatLon::new(55.7000, 13.1000);
        let proj = EnuProjector::new(origin);

        let target = LatLon::new(55.7045, 13.1080); // ~500m N, ~500m E
        let enu = proj.to_enu(target);
        assert!((enu.x - 501.8).abs() < 1.0);
        assert!((enu.y - 500.9).abs() < 1.0);

        let back = proj.to_lat_lon(enu);
        assert!((back.lat - target.lat).abs() < 1e-9);
        assert!((back.lon - target.lon).abs() < 1e-9);
    }

    #[test]
    fn nav_degrees_conversion() {
        assert!((Vec2::from_nav_degrees(0.0).y - 1.0).abs() < 1e-12);
        assert!((Vec2::from_nav_degrees(90.0).x - 1.0).abs() < 1e-12);
        assert!((Vec2::new(1.0, 0.0).to_nav_degrees() - 90.0).abs() < 1e-12);
        assert!((Vec2::new(-1.0, 0.0).to_nav_degrees() - 270.0).abs() < 1e-12);
    }
}
