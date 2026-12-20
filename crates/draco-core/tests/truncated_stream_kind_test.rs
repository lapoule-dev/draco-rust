//! A stream that ends early says so by its kind.
//!
//! A caller fed from the network has to tell a short read -- a tile cut in
//! transit, worth fetching again -- from a stream that is whole and wrong.
//! The decoder's reads report [`ErrorKind::Buffer`] when the input runs out;
//! a layer that adds its own words to that error has to keep the kind, or
//! every short read upstream of it comes out as [`ErrorKind::General`].

use draco_core::decoder_buffer::DecoderBuffer;
use draco_core::draco_types::DataType;
use draco_core::encoder_buffer::EncoderBuffer;
use draco_core::encoder_options::EncoderOptions;
use draco_core::geometry_attribute::{GeometryAttributeType, PointAttribute};
use draco_core::point_cloud::PointCloud;
use draco_core::point_cloud_decoder::PointCloudDecoder;
use draco_core::point_cloud_encoder::PointCloudEncoder;
use draco_core::ErrorKind;

fn decode(bytes: &[u8]) -> Result<PointCloud, draco_core::DracoError> {
    let mut cloud = PointCloud::new();
    PointCloudDecoder::new().decode(&mut DecoderBuffer::new(bytes), &mut cloud)?;
    Ok(cloud)
}

/// A header that stops before its flags: the flags' read ran out of input,
/// and the error says `Buffer`, not `General`.
#[test]
fn a_header_cut_before_its_flags_is_a_buffer_error() {
    let mut bytes = b"DRACO".to_vec();
    bytes.extend_from_slice(&[2, 2, 0, 0]);
    let err = decode(&bytes).expect_err("no flags");
    assert_eq!(err.kind(), ErrorKind::Buffer, "{err}");
}

/// Every prefix of a real stream returns, never panics, and one cut inside
/// the attribute's own header is a `Buffer` error too.
#[test]
fn every_prefix_of_a_stream_returns_and_short_reads_say_buffer() {
    const POINTS: usize = 64;
    let mut cloud = PointCloud::new();
    cloud.set_num_points(POINTS);
    let mut position = PointAttribute::new();
    position.init(
        GeometryAttributeType::Position,
        3,
        DataType::Float32,
        false,
        POINTS,
    );
    let values: Vec<f32> = (0..POINTS * 3).map(|i| (i * 7 % 101) as f32).collect();
    position.buffer_mut().update_f32s_le(0, &values);
    cloud.add_attribute(position);

    let mut options = EncoderOptions::new();
    options.set_attribute_int(0, "quantization_bits", 11);
    let mut encoder = PointCloudEncoder::new();
    encoder.set_point_cloud(cloud);
    let mut buffer = EncoderBuffer::new();
    encoder.encode(&options, &mut buffer).expect("encode");
    let stream = buffer.data();
    assert!(decode(stream).is_ok(), "the whole stream decodes");

    let mut buffer_kinds = 0;
    for len in 0..stream.len() {
        if let Err(err) = decode(&stream[..len]) {
            if err.kind() == ErrorKind::Buffer {
                buffer_kinds += 1;
            }
        }
    }
    // The header's flags and the attribute header's counts are each a read
    // that a cut runs out on.
    assert!(
        buffer_kinds >= 2,
        "short reads reported as Buffer: {buffer_kinds}"
    );
}
