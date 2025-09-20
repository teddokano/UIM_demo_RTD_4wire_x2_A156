/*
 *  @author Tedd OKANO
 *
 *  Released under the MIT license
 */

#include	"r01lib.h"
#include	"afe/NAFE13388_UIM.h"
#include	"utils.h"

enum gain {
	GAIN_0_2	= 0,
	GAIN_0_4,
	GAIN_0_8,
	GAIN_1_0,
	GAIN_2_0,
	GAIN_4_0,
	GAIN_8_0,
	GAIN_16_0,
};

enum iexc_idx {
	IEXC_0A		=  0,
	IEXC_977nA,
	IEXC_2uA,
	IEXC_3_9uA,
	IEXC_7_8uA,
	IEXC_15_6uA,
	IEXC_31_3uA,
	IEXC_62_5uA,
	IEXC_125uA,
	IEXC_250uA,
	IEXC_375uA,
	IEXC_500uA,
	IEXC_750uA,
	IEXC_1_0mA,
	IEXC_1_5mA,
	IEXC_2_0mA,
};

double 		gain_val[]	= { 0.2, 0.4, 0.8, 1, 2, 4, 8, 16 };
double	 	iexc_val[]	= { 0, 977.0e-9, 2.0e-6, 3.9e-6, 7.8e-6, 15.6e-6, 31.3e-6, 62.5e-6, 125.0e-6, 250.0e-6, 375.0e-6, 500.0e-6, 750.0e-6, 1.0e-3, 1.5e-3, 2.0e-3 };

uint8_t		iexc_selector[]	= { 6, 7, 8, 9, 10, 11, 12, 13 };


SPI				spi( ARD_MOSI, ARD_MISO, ARD_SCK, ARD_CS );	//	MOSI, MISO, SCLK, CS
NAFE13388_UIM	afe( spi );

constexpr uint16_t	CC_0	= 0x0011;
constexpr uint16_t	CC_1	= 0x00BC;
constexpr uint16_t	CC_2	= 0x8480;
constexpr uint16_t	CC_3	= 0x8200;

constexpr int	EXC0	= 1;
constexpr int	DIFF0	= 2;
constexpr int	EXC1	= 3;
constexpr int	DIFF1	= 4;
constexpr int	ACOM	= 7;

uint16_t	meas[ 4 ][ 4 ]	= {
	{ DIFF0 << 12 | DIFF0 << 8 | CC_0, 0x8000 | CC_1, CC_2, EXC0 << 3 | 0x0 << 0 | CC_3 },
	{  ACOM << 12 | DIFF0 << 8 | CC_0, 0x8000 | CC_1, CC_2, EXC0 << 3 | 0x0 << 0 | CC_3 },
	{ DIFF1 << 12 | DIFF1 << 8 | CC_0, 0x8000 | CC_1, CC_2, EXC1 << 3 | 0x0 << 0 | CC_3 },
	{  ACOM << 12 | DIFF1 << 8 | CC_0, 0x8000 | CC_1, CC_2, EXC1 << 3 | 0x0 << 0 | CC_3 },
};


void set_gain_and_iexc( int g_idx, int i_idx )
{
	for ( auto i = 0; i < 4; i++ )
	{
		meas[ i ][ 0 ]	&= ~0x00E0;
		meas[ i ][ 0 ]	|= g_idx << 5;

		meas[ i ][ 3 ]	&= ~0x3C00;
		meas[ i ][ 3 ]	|= i_idx << 10;
	}

	for ( auto i = 0; i < 4; i++ )
		afe.open_logical_channel( i, meas[ i ] );
}

int main( void )
{
	/*
	 *		starting NAFE
	 */
	printf( "***** Hello, NAFE13388 UIM board! *****\r\n" );

	spi.frequency( 1'000'000 );
	spi.mode( 1 );

	afe.begin();

	/*
	 *		showing register info
	 */

	uint64_t	sn	= afe.serial_number();

	printf( "part number   = %04lX (revision: %01X)\r\n", afe.part_number(), afe.revision_number() );
	printf( "serial number = %06lX%06lX\r\n", (uint32_t)(sn >> 24), (uint32_t)sn & 0xFFFFFF );	//	to use NewlibNano
	printf( "die temperature = %f℃\r\n", afe.temperature() );

	constexpr int	n_gain	= GAIN_16_0;
	constexpr int	n_iexc	= IEXC_250uA;
	
	set_gain_and_iexc( n_gain, n_iexc );
	printf( "   gain = %4.1lf, iexc = %lg: \r\n", gain_val[ n_gain ], iexc_val[ n_iexc ] );

	afe.reg( OFFSET_COEFF8, afe.reg( OPT_COEF3 ) );
	afe.reg( GAIN_COEFF8,   afe.reg( OPT_COEF4 ) );

	RegVct	registers	= { OPT_COEF3, OPT_COEF4, OPT_COEF5, OPT_COEF6, OPT_COEF7, OPT_COEF8, OPT_COEF9, OPT_COEF10 };
	reg_dump( GAIN_COEFF0, 32 );
	reg_dump( registers );
	
	/*
	 *		RTD measurement
	 */

	int32_t	lc_data[ 4 ];
	double	voltage[ 2 ];
	double	resistance[ 2 ];
	
	while ( true )
	{
		for ( auto lc = 0; lc < 4; lc++ )
			lc_data[ lc ]	= afe.start_and_read( lc );

		for ( auto i = 0; i < 2; i++ )
		{
			voltage[ i ]		= afe.raw2uv( 0, lc_data[ i * 2 ] - lc_data[ i * 2 + 1 ] ) / 1e6;
			resistance[  i ]	= voltage[ i ] / iexc_val[ n_iexc ];
		}
		
		for ( auto i = 0; i < 2; i++ )
		{
			printf( "  V_rtd%d = %10.8lf,", i, voltage[ i ]    );
			printf( "  R_rtd%d = %10.8lf,", i, resistance[ i ] );
		}
		printf( "\r\n" );
	}
}
